#include "payirbot/RobotController.h"

#include "payirbot/GPIOManager.h"

#include <algorithm>
#include <cmath>
#include <exception>
#include <sstream>

namespace payirbot {

namespace {

using std::chrono::duration_cast;
using std::chrono::milliseconds;

long long toMs(IClock::Duration d) {
    return duration_cast<milliseconds>(d).count();
}

std::string clientText(ClientId client) {
    return client == kLocalClient ? std::string("local") : "client " + std::to_string(client);
}

IClock::Duration worstMeasurement(const UltrasonicConfig& c) {
    return c.triggerPulse + c.echoStartTimeout + c.echoTimeout + c.pollInterval;
}

}  // namespace

ObstacleConfig obstacleConfigFor(const RobotControllerConfig& config) {
    ObstacleConfig c;
    c.thresholdCm = config.obstacleThresholdCm;
    c.interSensorDelay = config.interSensorDelay;
    return c;
}

SafetyMonitorConfig safetyMonitorConfigFor(const RobotControllerConfig& config) {
    SafetyMonitorConfig c;
    c.thresholdCm = config.obstacleThresholdCm;
    c.requiredClearScans = config.requiredClearScans;
    return c;
}

const char* toString(RobotState state) noexcept {
    switch (state) {
        case RobotState::Idle: return "IDLE";
        case RobotState::LineFollowing: return "LINE_FOLLOWING";
        case RobotState::SafetyStop: return "SAFETY_STOP";
        case RobotState::LineLost: return "LINE_LOST";
        case RobotState::EmergencyStop: return "EMERGENCY_STOP";
        case RobotState::Error: return "ERROR";
    }
    return "ERROR";
}

RobotController::RobotController(TB6612MotorDriver& motors, LineSensorArray& lineSensors,
                                 UltrasonicSensor& leftUltrasonic, UltrasonicSensor& rightUltrasonic,
                                 IClock& clock, RobotControllerConfig config, ILineLog* log)
    : motors_(motors),
      lineSensors_(lineSensors),
      clock_(clock),
      config_(config),
      detector_(leftUltrasonic, rightUltrasonic, clock, obstacleConfigFor(config)),
      monitor_(safetyMonitorConfigFor(config)),
      follower_(config.lineFollower),
      log_(log) {
    // A scan must be able to finish well inside the freshness limit, or the
    // watchdog would fire on every healthy scan.
    const IClock::Duration worstScan =
        2 * (IClock::Duration(config_.interSensorDelay) + std::max(worstMeasurement(leftUltrasonic.config()),
                                                                   worstMeasurement(rightUltrasonic.config())));
    if (IClock::Duration(config_.scanTimeout) <= worstScan) {
        throw RobotControllerConfigError("scanTimeout (" + std::to_string(config_.scanTimeout.count()) +
                                         " ms) must exceed the worst-case scan time (" +
                                         std::to_string(toMs(worstScan)) + " ms)");
    }
    if (config_.scanTimeout > milliseconds(10000)) {
        throw RobotControllerConfigError("scanTimeout must be at most 10000 ms");
    }
    if (config_.clientTimeout < milliseconds(100) || config_.clientTimeout > milliseconds(60000)) {
        throw RobotControllerConfigError("clientTimeout must be 100..60000 ms");
    }
    if (config_.controlStallTimeout < milliseconds(50) || config_.controlStallTimeout > milliseconds(5000)) {
        throw RobotControllerConfigError("controlStallTimeout must be 50..5000 ms");
    }
    motors_.stop();  // start from a known safe state (duty 0, direction LOW)
    startedAt_ = clock_.now();
    recordLocked("STATE_CHANGE", "IDLE: controller started; movement locked until 3 consecutive clear scans");
}

RobotController::~RobotController() {
    shutdown();
}

// ── helpers (mutex held) ────────────────────────────────────────────────

void RobotController::recordLocked(const std::string& type, const std::string& detail) {
    events_.push_back(ControllerEvent{clock_.now(), type, detail});
    while (events_.size() > kMaxRecentEvents) {
        events_.pop_front();
    }
    if (log_ != nullptr) {
        // Phase 7.1 (F6): never write to an output while holding the mutex;
        // the sink only queues the line (ILineLog::append never blocks).
        try {
            log_->append("[controller] " + type + ": " + detail);
        } catch (...) {
        }
    }
}

void RobotController::recordSafetyEventsLocked(const std::vector<SafetyEvent>& events) {
    for (const SafetyEvent& e : events) {
        recordLocked(toString(e.type), e.detail);
    }
}

void RobotController::setStateLocked(RobotState state, const std::string& reason) {
    stateReason_ = reason;
    if (state == state_) {
        return;
    }
    state_ = state;
    recordLocked("STATE_CHANGE", std::string(toString(state)) + ": " + reason);
}

void RobotController::stopMotorsLocked() {
    motors_.stop();
}

void RobotController::enterErrorLocked(const std::string& what) noexcept {
    motors_.emergencyStop();  // noexcept: duty 0, direction LOW, STBY LOW, latched
    controllingClient_.reset();
    state_ = RobotState::Error;
    try {
        stateReason_ = what;
        recordLocked("STATE_CHANGE", "ERROR: " + what);
    } catch (...) {
    }
}

template <typename Fn>
CommandResult RobotController::guardedLocked(Fn&& body) noexcept {
    try {
        return body();
    } catch (const std::exception& e) {
        enterErrorLocked(std::string("internal error: ") + e.what());
    } catch (...) {
        enterErrorLocked("internal error: unknown exception");
    }
    CommandResult r;
    r.code = "CONTROLLER_ERROR";
    r.message = "controller entered ERROR; motors stopped";
    r.state = state_;
    return r;
}

CommandResult RobotController::refuseLocked(const std::string& code, const std::string& message) const {
    CommandResult r;
    r.ok = false;
    r.code = code;
    r.message = message;
    r.state = state_;
    return r;
}

std::optional<CommandResult> RobotController::refuseIfLatchedLocked() const {
    if (shutDown_) {
        return refuseLocked("SHUT_DOWN", "controller is shut down");
    }
    if (state_ == RobotState::EmergencyStop) {
        return refuseLocked("EMERGENCY_STOP_ACTIVE", "emergency stop is latched; send RESET first");
    }
    if (state_ == RobotState::Error) {
        return refuseLocked("CONTROLLER_ERROR", "controller is in ERROR (" + stateReason_ + "); send RESET first");
    }
    return std::nullopt;
}

bool RobotController::scanFreshLocked(IClock::Duration now) const {
    return lastScanAt_.has_value() && !scanStale_ && now - *lastScanAt_ <= IClock::Duration(config_.scanTimeout);
}

bool RobotController::permittedLocked(IClock::Duration now) const {
    return monitor_.isMovementPermitted() && scanFreshLocked(now);
}

void RobotController::checkWatchdogLocked(IClock::Duration now) {
    const IClock::Duration reference = lastScanAt_ ? *lastScanAt_ : startedAt_;
    const IClock::Duration age = now - reference;
    if (age <= IClock::Duration(config_.scanTimeout)) {
        return;
    }
    const std::string reason = (lastScanAt_ ? "no obstacle scan for " + std::to_string(toMs(age)) + " ms"
                                            : "no obstacle scan since start (" + std::to_string(toMs(age)) + " ms)") +
                               ", limit " + std::to_string(config_.scanTimeout.count()) + " ms";
    if (!scanStale_) {
        scanStale_ = true;
        recordLocked("SCAN_STALE", reason);
    }
    // Every step while stale: keeps the clear counter at 0 so recovery needs
    // three fresh consecutive clear scans.
    recordSafetyEventsLocked(monitor_.invalidate(reason));
}

CommandResult RobotController::beginMovingLocked(ClientId client, const char* command) {
    const IClock::Duration now = clock_.now();
    checkWatchdogLocked(now);
    if (!scanFreshLocked(now)) {
        return refuseLocked("NOT_PERMITTED", std::string(command) + " refused: no fresh obstacle scan" +
                                                 (lastScanAt_ ? " (last " + std::to_string(toMs(now - *lastScanAt_)) +
                                                                    " ms ago)"
                                                              : " (none yet)"));
    }
    if (!monitor_.isMovementPermitted()) {
        return refuseLocked("NOT_PERMITTED",
                            std::string(command) + " refused: safety state " + toString(monitor_.getSafetyState()) +
                                ", " + std::to_string(monitor_.getConsecutiveClearCount()) + "/" +
                                std::to_string(config_.requiredClearScans) + " consecutive clear scans");
    }
    follower_.reset();
    lastLine_.reset();
    lastLoopActivity_ = now;  // the stall deadline starts when movement starts
    controllingClient_ = client;
    if (client != kLocalClient) {
        lastActivity_[client] = now;
    }
    setStateLocked(RobotState::LineFollowing, std::string(command) + " by " + clientText(client));
    CommandResult r;
    r.ok = true;
    r.message = "line following; speeds are applied from the next control step";
    r.state = state_;
    return r;
}

ControllerStatus RobotController::statusLocked() const {
    const IClock::Duration now = clock_.now();
    ControllerStatus s;
    s.state = state_;
    s.stateReason = stateReason_;
    s.movementPermitted = permittedLocked(now);
    s.safetyState = monitor_.getSafetyState();
    s.consecutiveClearScans = monitor_.getConsecutiveClearCount();
    s.requiredClearScans = config_.requiredClearScans;
    s.obstacleLatched = monitor_.obstacleLatched();
    s.faultLatched = monitor_.faultLatched();
    if (lastScanAt_) {
        s.scanAge = now - *lastScanAt_;
    }
    s.scanFresh = scanFreshLocked(now);
    s.obstacleThresholdCm = config_.obstacleThresholdCm;
    const MotorStatus m = motors_.status();
    s.leftTrackSpeed = m.left.speed;
    s.rightTrackSpeed = m.right.speed;
    s.motorEmergencyStopLatched = m.emergencyStopLatched;
    s.motorPowerLocked = !GPIOManager::kMotorPowerAllowed;
    s.controllingClient = controllingClient_;
    return s;
}

void RobotController::stepLocked() {
    const IClock::Duration now = clock_.now();
    if (state_ == RobotState::EmergencyStop || state_ == RobotState::Error) {
        return;  // motors latched off
    }
    checkWatchdogLocked(now);

    if (state_ != RobotState::LineFollowing) {
        // Defensive: nothing but LINE_FOLLOWING may leave a non-zero duty.
        const MotorStatus m = motors_.status();
        if (m.left.duty != 0.0 || m.right.duty != 0.0) {
            stopMotorsLocked();
        }
        return;
    }

    if (controllingClient_ && *controllingClient_ != kLocalClient) {
        const auto it = lastActivity_.find(*controllingClient_);
        if (it == lastActivity_.end() || now - it->second > IClock::Duration(config_.clientTimeout)) {
            stopMotorsLocked();
            const std::string who = clientText(*controllingClient_);
            controllingClient_.reset();
            setStateLocked(RobotState::Idle, who + " sent nothing for over " +
                                                 std::to_string(config_.clientTimeout.count()) + " ms");
            return;
        }
    }

    if (!permittedLocked(now)) {
        stopMotorsLocked();
        const std::string why = scanFreshLocked(now) ? std::string("safety ") + toString(monitor_.getSafetyState()) +
                                                           ": " + monitor_.lastDetail()
                                                     : std::string("obstacle scans are stale");
        setStateLocked(RobotState::SafetyStop, why);
        return;
    }

    const LineReading reading = lineSensors_.read();  // throws -> ERROR
    const LineFollowResult result = follower_.update(reading);
    lastLine_ = result;
    if (result.status != LineStatus::Detected && !result.searching) {
        stopMotorsLocked();
        std::string why = std::string("line ") + toString(result.status);
        if (result.status == LineStatus::Ambiguous) {
            why += std::string(" (") + toString(result.ambiguity) + ")";
        }
        setStateLocked(RobotState::LineLost, why);
        return;
    }
    motors_.setTrackSpeeds(result.leftSpeed, result.rightSpeed);
}

// ── public API ──────────────────────────────────────────────────────────

void RobotController::step() {
    const std::lock_guard<std::timed_mutex> lock(mutex_);
    if (shutDown_) {
        return;
    }
    lastLoopActivity_ = clock_.now();
    guardedLocked([&] {
        stepLocked();
        return CommandResult{true, "", "", state_};
    });
}

ObstacleReport RobotController::scanObstacles() {
    // The detector is used only from the scan thread, so the (blocking) scan
    // runs without the controller mutex.
    const ObstacleReport report = detector_.scan();
    onObstacleScan(report);
    return report;
}

void RobotController::onObstacleScan(const ObstacleReport& report) {
    const std::lock_guard<std::timed_mutex> lock(mutex_);
    if (shutDown_) {
        return;
    }
    guardedLocked([&] {
        lastScanAt_ = clock_.now();
        lastScan_ = report;
        if (scanStale_) {
            scanStale_ = false;
            recordLocked("SCAN_FRESH", "obstacle scans resumed (scan " + std::to_string(report.sequence) + ")");
        }
        recordSafetyEventsLocked(monitor_.onScan(report));
        if (state_ == RobotState::LineFollowing && !monitor_.isMovementPermitted()) {
            stopMotorsLocked();
            setStateLocked(RobotState::SafetyStop,
                           std::string("safety ") + toString(monitor_.getSafetyState()) + ": " + monitor_.lastDetail());
        }
        return CommandResult{true, "", "", state_};
    });
}

LoopCheck RobotController::superviseControlLoop(std::chrono::milliseconds lockWait) noexcept {
    try {
        std::unique_lock<std::timed_mutex> lock(mutex_, std::defer_lock);
        if (!lock.try_lock_for(lockWait)) {
            // Someone holds the lock (after F6 only short GPIO work should).
            // The motor driver is not thread-safe, so do not touch it; the
            // caller reports this and retries on its next wake-up.
            superviseLockBusy_.fetch_add(1);
            return LoopCheck::LockBusy;
        }
        if (shutDown_ || state_ == RobotState::EmergencyStop || state_ == RobotState::Error) {
            return LoopCheck::Healthy;  // motors already latched off
        }
        const IClock::Duration now = clock_.now();
        const IClock::Duration idle = now - lastLoopActivity_;
        if (idle <= IClock::Duration(config_.controlStallTimeout)) {
            return LoopCheck::Healthy;
        }
        const MotorStatus m = motors_.status();
        if (state_ != RobotState::LineFollowing && m.left.duty == 0.0 && m.right.duty == 0.0) {
            return LoopCheck::Healthy;  // nothing is moving: a quiet loop is harmless
        }
        stopMotorsLocked();
        const std::string reason = "control loop stalled: no control step for " + std::to_string(toMs(idle)) +
                                   " ms, limit " + std::to_string(config_.controlStallTimeout.count()) + " ms";
        recordLocked("CONTROL_LOOP_STALL", reason);
        if (state_ == RobotState::LineFollowing) {
            setStateLocked(RobotState::SafetyStop, reason);  // RESUME required; never restarts by itself
        }
        return LoopCheck::StallStopped;
    } catch (...) {
        reportExternalError("control loop supervisor failed");
        return LoopCheck::StallStopped;
    }
}

void RobotController::reportExternalError(const std::string& what) noexcept {
    try {
        const std::lock_guard<std::timed_mutex> lock(mutex_);
        enterErrorLocked(what);
    } catch (...) {
        motors_.emergencyStop();
    }
}

CommandResult RobotController::start(ClientId client) {
    const std::lock_guard<std::timed_mutex> lock(mutex_);
    return guardedLocked([&] {
        if (auto refused = refuseIfLatchedLocked()) {
            return *refused;
        }
        if (state_ != RobotState::Idle) {
            return refuseLocked("INVALID_STATE", std::string("START is accepted only in IDLE (now ") +
                                                     toString(state_) + "); use RESUME or STOP");
        }
        return beginMovingLocked(client, "START");
    });
}

CommandResult RobotController::resume(ClientId client) {
    const std::lock_guard<std::timed_mutex> lock(mutex_);
    return guardedLocked([&] {
        if (auto refused = refuseIfLatchedLocked()) {
            return *refused;
        }
        if (state_ != RobotState::SafetyStop && state_ != RobotState::LineLost) {
            return refuseLocked("INVALID_STATE", std::string("RESUME is accepted only in SAFETY_STOP or LINE_LOST (now ") +
                                                     toString(state_) + ")");
        }
        return beginMovingLocked(client, "RESUME");
    });
}

CommandResult RobotController::stop(ClientId client) {
    const std::lock_guard<std::timed_mutex> lock(mutex_);
    return guardedLocked([&] {
        if (shutDown_) {
            return refuseLocked("SHUT_DOWN", "controller is shut down");
        }
        stopMotorsLocked();
        CommandResult r;
        r.ok = true;
        if (state_ == RobotState::EmergencyStop || state_ == RobotState::Error) {
            r.message = std::string("motors stopped; ") + toString(state_) + " stays latched until RESET";
        } else {
            controllingClient_.reset();
            setStateLocked(RobotState::Idle, "STOP by " + clientText(client));
            r.message = "stopped";
        }
        r.state = state_;
        return r;
    });
}

CommandResult RobotController::emergencyStop(ClientId client) noexcept {
    // The mutex is only ever held briefly (scans run outside it), so taking
    // it first does not delay the stop noticeably and avoids racing the scan
    // thread inside the (not thread-safe) motor driver.
    try {
        const std::lock_guard<std::timed_mutex> lock(mutex_);
        motors_.emergencyStop();
        controllingClient_.reset();
        if (state_ != RobotState::Error) {
            setStateLocked(RobotState::EmergencyStop, "EMERGENCY_STOP by " + clientText(client));
        }
        CommandResult r;
        r.ok = true;
        r.message = "emergency stop latched; motors off; RESET required";
        r.state = state_;
        return r;
    } catch (...) {
        motors_.emergencyStop();
        CommandResult r;
        r.ok = true;  // the motors are stopped and latched regardless
        r.message = "emergency stop latched (bookkeeping failed)";
        r.state = RobotState::EmergencyStop;
        return r;
    }
}

CommandResult RobotController::reset(ClientId client) {
    const std::lock_guard<std::timed_mutex> lock(mutex_);
    return guardedLocked([&] {
        if (shutDown_) {
            return refuseLocked("SHUT_DOWN", "controller is shut down");
        }
        if (state_ != RobotState::EmergencyStop && state_ != RobotState::Error) {
            return refuseLocked("INVALID_STATE", std::string("RESET only clears EMERGENCY_STOP or ERROR (now ") +
                                                     toString(state_) + ")");
        }
        motors_.clearEmergencyStop();
        stopMotorsLocked();
        follower_.reset();
        lastLine_.reset();
        controllingClient_.reset();
        setStateLocked(RobotState::Idle, "RESET by " + clientText(client));
        CommandResult r;
        r.ok = true;
        r.message = "reset to IDLE; motors stay stopped until START";
        r.state = state_;
        return r;
    });
}

void RobotController::noteClientActivity(ClientId client) {
    if (client == kLocalClient) {
        return;
    }
    const std::lock_guard<std::timed_mutex> lock(mutex_);
    lastActivity_[client] = clock_.now();
}

void RobotController::clientDisconnected(ClientId client) {
    const std::lock_guard<std::timed_mutex> lock(mutex_);
    lastActivity_.erase(client);
    if (!controllingClient_ || *controllingClient_ != client) {
        return;
    }
    guardedLocked([&] {
        controllingClient_.reset();
        if (state_ == RobotState::LineFollowing || state_ == RobotState::SafetyStop ||
            state_ == RobotState::LineLost) {
            stopMotorsLocked();
            setStateLocked(RobotState::Idle, "controlling " + clientText(client) + " disconnected");
        }
        return CommandResult{true, "", "", state_};
    });
}

ControllerStatus RobotController::status() const {
    const std::lock_guard<std::timed_mutex> lock(mutex_);
    return statusLocked();
}

ControllerDiagnostics RobotController::diagnostics() const {
    const std::lock_guard<std::timed_mutex> lock(mutex_);
    ControllerDiagnostics d;
    d.takenAt = clock_.now();
    d.status = statusLocked();
    d.lastScan = lastScan_;
    d.lastLine = lastLine_;
    d.lastSafetyDetail = monitor_.lastDetail();
    d.recentEvents.assign(events_.begin(), events_.end());
    return d;
}

void RobotController::shutdown() noexcept {
    try {
        const std::lock_guard<std::timed_mutex> lock(mutex_);
        if (shutDown_) {
            return;
        }
        shutDown_ = true;
        controllingClient_.reset();
        try {
            motors_.stop();
        } catch (...) {
            motors_.emergencyStop();
        }
        if (state_ != RobotState::EmergencyStop && state_ != RobotState::Error) {
            state_ = RobotState::Idle;
        }
        stateReason_ = "controller shut down";
        recordLocked("STATE_CHANGE", "controller shut down; motors stopped");
    } catch (...) {
        motors_.emergencyStop();
    }
}

}  // namespace payirbot

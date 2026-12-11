#pragma once
// Phase 6: the central robot controller. It coordinates the motor driver,
// line sensors, line follower, obstacle detector and obstacle safety monitor.
//
// Ownership: the controller builds the ObstacleDetector and the
// ObstacleSafetyMonitor itself, both from ONE shared threshold
// (RobotControllerConfig::obstacleThresholdCm), so they cannot drift apart.
// It borrows the motor driver, line sensor array, both ultrasonic sensors and
// the clock; they must outlive it.
//
// States:
//   IDLE            stopped, waiting for START
//   LINE_FOLLOWING  moving: line-follower speeds are applied every step()
//   SAFETY_STOP     stopped because the safety monitor revoked permission
//                   (obstacle, sensor fault, stale scans). Needs RESUME.
//   LINE_LOST       stopped because the line was lost or ambiguous. Needs RESUME.
//   EMERGENCY_STOP  latched; only RESET leaves it (to IDLE, still stopped)
//   ERROR           an internal error stopped everything; only RESET leaves it
//
// Priority, highest first, applied on every step():
//   1. Emergency stop / error: motors latched off, nothing else runs.
//   2. Scan freshness (watchdog): no obstacle scan for scanTimeout ->
//      ObstacleSafetyMonitor::invalidate(), which revokes permission and
//      restarts the three-consecutive-clear-scan rule.
//   3. Obstacle safety lock, sensor faults, stale data: no permission ->
//      motors stopped, LINE_FOLLOWING -> SAFETY_STOP.
//   4. Controlling-client liveness: the client that started the robot
//      disconnected, or sent nothing for clientTimeout -> STOP to IDLE.
//   5. Only then are line-follower speeds applied.
//
// Never restarts on its own: when the safety lock is released, the robot
// stays in SAFETY_STOP until a RESUME command. START and RESUME are refused
// unless movement is permitted right now and the last scan is fresh.
//
// Any exception inside the controller enters ERROR, which latches the motor
// driver's emergency stop (duty 0, direction LOW). STBY is never driven HIGH
// (motor power stays locked at build level).
//
// Thread safety: every public method takes one internal mutex. scanObstacles()
// runs the (blocking, ~190 ms) detector scan WITHOUT that mutex, then takes it
// to apply the result, so commands and step() are never blocked by a scan.

#include "payirbot/AsyncLineLog.h"
#include "payirbot/Clock.h"
#include "payirbot/LineFollower.h"
#include "payirbot/LineSensorArray.h"
#include "payirbot/ObstacleDetector.h"
#include "payirbot/ObstacleSafetyMonitor.h"
#include "payirbot/TB6612MotorDriver.h"
#include "payirbot/UltrasonicSensor.h"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <map>
#include <mutex>
#include <optional>
#include <ostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace payirbot {

using ClientId = std::uint64_t;
// Commands issued in-process (tests, the runtime itself). Not subject to the
// client disconnect / heartbeat rules.
inline constexpr ClientId kLocalClient = 0;

class RobotControllerConfigError : public std::invalid_argument {
public:
    using std::invalid_argument::invalid_argument;
};

struct RobotControllerConfig {
    double obstacleThresholdCm = 25.0;               // shared by detector AND monitor
    std::chrono::milliseconds interSensorDelay{60};  // between ultrasonic pings
    unsigned requiredClearScans = 3;                 // consecutive clear scans to release
    std::chrono::milliseconds scanTimeout{500};      // max age of the last obstacle scan
    std::chrono::milliseconds clientTimeout{2000};   // controlling client must send something this often
    // Phase 7.1 (F7): if no control step() runs for longer than this while
    // LINE_FOLLOWING, superviseControlLoop() (its own thread) stops the motors.
    std::chrono::milliseconds controlStallTimeout{200};
    LineFollowerConfig lineFollower;
};

// Derived configs: both use config.obstacleThresholdCm.
ObstacleConfig obstacleConfigFor(const RobotControllerConfig& config);
SafetyMonitorConfig safetyMonitorConfigFor(const RobotControllerConfig& config);

// Result of one superviseControlLoop() check.
enum class LoopCheck {
    Healthy,       // moving and the control loop is running, or nothing to supervise
    StallStopped,  // the loop stalled while moving: motors stopped, SAFETY_STOP
    LockBusy,      // could not get the controller lock in time; nothing touched
};

enum class RobotState { Idle, LineFollowing, SafetyStop, LineLost, EmergencyStop, Error };
const char* toString(RobotState state) noexcept;  // e.g. "LINE_FOLLOWING"

struct CommandResult {
    bool ok = false;
    std::string code;     // "" when ok, otherwise e.g. "NOT_PERMITTED"
    std::string message;
    RobotState state = RobotState::Idle;
};

struct ControllerEvent {
    IClock::Duration at{0};
    std::string type;     // e.g. "STATE_CHANGE", "SCAN_STALE", "OBSTACLE_DETECTED"
    std::string detail;
};

struct ControllerStatus {
    RobotState state = RobotState::Idle;
    std::string stateReason;
    bool movementPermitted = false;  // safety monitor permission AND fresh scans
    SafetyState safetyState = SafetyState::Locked;
    unsigned consecutiveClearScans = 0;
    unsigned requiredClearScans = 3;
    bool obstacleLatched = false;
    bool faultLatched = false;
    std::optional<IClock::Duration> scanAge;  // empty: no scan yet
    bool scanFresh = false;
    double obstacleThresholdCm = 0.0;
    double leftTrackSpeed = 0.0;
    double rightTrackSpeed = 0.0;
    bool motorEmergencyStopLatched = false;
    bool motorPowerLocked = true;  // STBY can never be driven HIGH in this build
    std::optional<ClientId> controllingClient;
};

struct ControllerDiagnostics {
    IClock::Duration takenAt{0};  // controller clock when this was taken
    ControllerStatus status;
    std::optional<ObstacleReport> lastScan;
    std::optional<LineFollowResult> lastLine;
    std::string lastSafetyDetail;
    std::vector<ControllerEvent> recentEvents;  // oldest first
};

class RobotController {
public:
    static constexpr std::size_t kMaxRecentEvents = 32;

    RobotController(TB6612MotorDriver& motors, LineSensorArray& lineSensors, UltrasonicSensor& leftUltrasonic,
                    UltrasonicSensor& rightUltrasonic, IClock& clock, RobotControllerConfig config = {},
                    ILineLog* log = nullptr);
    ~RobotController();

    RobotController(const RobotController&) = delete;
    RobotController& operator=(const RobotController&) = delete;

    // ── Commands ──
    CommandResult start(ClientId client = kLocalClient);
    CommandResult resume(ClientId client = kLocalClient);
    CommandResult stop(ClientId client = kLocalClient);
    CommandResult emergencyStop(ClientId client = kLocalClient) noexcept;
    CommandResult reset(ClientId client = kLocalClient);

    // ── Client liveness (from the socket server) ──
    void noteClientActivity(ClientId client);
    void clientDisconnected(ClientId client);

    // ── Periodic work ──
    void step();                         // control tick: watchdog, safety, line following
    ObstacleReport scanObstacles();      // blocking scan, then onObstacleScan()
    void onObstacleScan(const ObstacleReport& report);
    // Something outside the controller failed (e.g. the scan thread).
    void reportExternalError(const std::string& what) noexcept;
    // Phase 7.1 (F7): called from an independent thread (~every 20 ms). Waits
    // at most lockWait for the controller lock; never touches the motors
    // without it.
    LoopCheck superviseControlLoop(std::chrono::milliseconds lockWait) noexcept;
    std::uint64_t superviseLockBusyCount() const noexcept { return superviseLockBusy_.load(); }

    // ── Read-only views ──
    ControllerStatus status() const;
    ControllerDiagnostics diagnostics() const;
    const RobotControllerConfig& config() const { return config_; }
    const ObstacleConfig& obstacleConfig() const { return detector_.config(); }
    const SafetyMonitorConfig& safetyMonitorConfig() const { return monitor_.config(); }

    // Motors to the safe state; the controller refuses movement afterwards.
    void shutdown() noexcept;

private:
    void stepLocked();
    void checkWatchdogLocked(IClock::Duration now);
    bool scanFreshLocked(IClock::Duration now) const;
    bool permittedLocked(IClock::Duration now) const;
    CommandResult refuseLocked(const std::string& code, const std::string& message) const;
    std::optional<CommandResult> refuseIfLatchedLocked() const;
    CommandResult beginMovingLocked(ClientId client, const char* command);
    void setStateLocked(RobotState state, const std::string& reason);
    void stopMotorsLocked();
    void enterErrorLocked(const std::string& what) noexcept;
    template <typename Fn>
    CommandResult guardedLocked(Fn&& body) noexcept;
    void recordLocked(const std::string& type, const std::string& detail);
    void recordSafetyEventsLocked(const std::vector<SafetyEvent>& events);
    ControllerStatus statusLocked() const;

    TB6612MotorDriver& motors_;
    LineSensorArray& lineSensors_;
    IClock& clock_;
    RobotControllerConfig config_;
    ObstacleDetector detector_;
    ObstacleSafetyMonitor monitor_;
    LineFollower follower_;
    ILineLog* log_;

    mutable std::timed_mutex mutex_;  // timed: the loop supervisor waits a bounded time
    IClock::Duration lastLoopActivity_{0};  // last step(), or the start of movement
    std::atomic<std::uint64_t> superviseLockBusy_{0};
    RobotState state_ = RobotState::Idle;
    std::string stateReason_ = "started";
    IClock::Duration startedAt_{0};
    std::optional<IClock::Duration> lastScanAt_;
    std::optional<ObstacleReport> lastScan_;
    bool scanStale_ = false;
    std::optional<LineFollowResult> lastLine_;
    std::optional<ClientId> controllingClient_;
    std::map<ClientId, IClock::Duration> lastActivity_;
    std::deque<ControllerEvent> events_;
    bool shutDown_ = false;
};

}  // namespace payirbot

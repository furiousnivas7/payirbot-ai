#include "payirbot/TB6612MotorDriver.h"

#include <algorithm>
#include <cmath>
#include <exception>
#include <string>

namespace payirbot {

// Phase 2: motor power must stay locked. This driver never writes STBY HIGH,
// and the build must not allow anything else to either.
static_assert(!GPIOManager::kMotorPowerAllowed,
              "Phase 2 requires motor power locked (PAYIRBOT_ALLOW_MOTOR_POWER=OFF)");

const char* toString(MotorDirection direction) noexcept {
    switch (direction) {
        case MotorDirection::Forward:
            return "FORWARD";
        case MotorDirection::Reverse:
            return "REVERSE";
        default:
            return "STOPPED";
    }
}

namespace {

bool finiteInRange(double value, double low, double high) {
    return std::isfinite(value) && value >= low && value <= high;
}

void validateConfig(const MotorConfig& config) {
    if (config.pwmFrequencyHz == 0) {
        throw MotorDriverError("motor config: pwmFrequencyHz must be > 0");
    }
    if (!finiteInRange(config.maxSpeed, 0.0, 1.0) || config.maxSpeed == 0.0) {
        throw MotorDriverError("motor config: maxSpeed must be in (0, 1]");
    }
    if (!finiteInRange(config.turnInnerRatio, 0.0, 1.0)) {
        throw MotorDriverError("motor config: turnInnerRatio must be in [0, 1]");
    }
}

}  // namespace

TB6612MotorDriver::TB6612MotorDriver(GPIOManager& gpio, IPwmChannel& leftPwm, IPwmChannel& rightPwm,
                                     MotorConfig config)
    : gpio_(gpio), leftPwm_(leftPwm), rightPwm_(rightPwm), config_(config) {
    validateConfig(config_);
    if (!gpio_.isActive()) {
        throw MotorDriverError("GPIO is not active");
    }
    try {
        leftPwm_.setFrequencyHz(config_.pwmFrequencyHz);
        rightPwm_.setFrequencyHz(config_.pwmFrequencyHz);
    } catch (const std::exception& error) {
        safeStateNoThrow();
        throw MotorDriverError(std::string("PWM setup failed: ") + error.what());
    }
    if (!safeStateNoThrow()) {
        throw MotorDriverError("could not put the motor driver in its safe state");
    }
    active_ = true;
}

TB6612MotorDriver::~TB6612MotorDriver() {
    shutdown();
}

// ── Validation ────────────────────────────────────────────────────────────

void TB6612MotorDriver::requireMovable() const {
    if (!active_) {
        throw MotorDriverError("motor driver is shut down");
    }
    if (emergencyStop_) {
        throw EmergencyStopActiveError("emergency stop is active: movement refused");
    }
}

double TB6612MotorDriver::validateMagnitude(double speed, const char* command) {
    if (!finiteInRange(speed, 0.0, 1.0)) {
        safeStateNoThrow();
        throw InvalidSpeedError(std::string(command) + ": speed must be a number in [0, 1]; motors stopped");
    }
    return std::min(speed, config_.maxSpeed);
}

double TB6612MotorDriver::validateSigned(double speed, const char* command) {
    if (!finiteInRange(speed, -1.0, 1.0)) {
        safeStateNoThrow();
        throw InvalidSpeedError(std::string(command) + ": speed must be a number in [-1, 1]; motors stopped");
    }
    const double magnitude = std::min(std::fabs(speed), config_.maxSpeed);
    return speed < 0.0 ? -magnitude : magnitude;
}

// ── Movement ──────────────────────────────────────────────────────────────

void TB6612MotorDriver::forward(double speed) {
    requireMovable();
    const double s = validateMagnitude(speed, "forward");
    applyTracks(s, s);
}

void TB6612MotorDriver::reverse(double speed) {
    requireMovable();
    const double s = validateMagnitude(speed, "reverse");
    applyTracks(-s, -s);
}

void TB6612MotorDriver::turnLeft(double speed) {
    requireMovable();
    const double s = validateMagnitude(speed, "turnLeft");
    applyTracks(s * config_.turnInnerRatio, s);
}

void TB6612MotorDriver::turnRight(double speed) {
    requireMovable();
    const double s = validateMagnitude(speed, "turnRight");
    applyTracks(s, s * config_.turnInnerRatio);
}

void TB6612MotorDriver::pivotLeft(double speed) {
    requireMovable();
    const double s = validateMagnitude(speed, "pivotLeft");
    applyTracks(-s, s);
}

void TB6612MotorDriver::pivotRight(double speed) {
    requireMovable();
    const double s = validateMagnitude(speed, "pivotRight");
    applyTracks(s, -s);
}

void TB6612MotorDriver::setTrackSpeeds(double left, double right) {
    requireMovable();
    // Validate both before touching any output.
    const double l = validateSigned(left, "setTrackSpeeds(left)");
    const double r = validateSigned(right, "setTrackSpeeds(right)");
    applyTracks(l, r);
}

void TB6612MotorDriver::applyTracks(double left, double right) {
    try {
        applySide(Side::Left, left);
        applySide(Side::Right, right);
    } catch (const std::exception& error) {
        safeStateNoThrow();
        throw MotorDriverError(std::string("motor output failed, motors stopped: ") + error.what());
    }
}

void TB6612MotorDriver::applySide(Side side, double speed) {
    const bool isLeft = side == Side::Left;
    IPwmChannel& pwm = isLeft ? leftPwm_ : rightPwm_;
    const PinRole in1 = isLeft ? PinRole::MotorAIn1 : PinRole::MotorBIn1;
    const PinRole in2 = isLeft ? PinRole::MotorAIn2 : PinRole::MotorBIn2;
    const bool invert = isLeft ? config_.invertLeft : config_.invertRight;
    TrackState& state = isLeft ? left_ : right_;

    const MotorDirection direction =
        speed > 0.0 ? MotorDirection::Forward : (speed < 0.0 ? MotorDirection::Reverse : MotorDirection::Stopped);
    const double duty = std::fabs(speed);

    if (direction != state.direction) {
        // Change direction only at zero duty, with both inputs LOW first, so
        // IN1 and IN2 are never HIGH together.
        pwm.setDutyCycle(0.0);
        gpio_.setOutput(in1, Level::Low);
        gpio_.setOutput(in2, Level::Low);
        state = TrackState{};
        if (direction != MotorDirection::Stopped) {
            const bool in1High = (direction == MotorDirection::Forward) != invert;
            gpio_.setOutput(in1High ? in1 : in2, Level::High);
        }
    }
    pwm.setDutyCycle(duty);
    state.direction = direction;
    state.duty = duty;
    state.speed = speed;
}

// ── Stopping ──────────────────────────────────────────────────────────────

void TB6612MotorDriver::stop() {
    if (!active_) {
        return;   // already in the safe state
    }
    if (!safeStateNoThrow()) {
        throw MotorDriverError("stop: could not drive every motor output to its safe state");
    }
}

void TB6612MotorDriver::emergencyStop() noexcept {
    emergencyStop_ = true;
    safeStateNoThrow();
}

void TB6612MotorDriver::clearEmergencyStop() {
    if (!active_) {
        throw MotorDriverError("motor driver is shut down");
    }
    // Make sure the motors really are in the safe state before unlatching.
    if (!safeStateNoThrow()) {
        throw MotorDriverError("emergency stop kept: outputs could not be confirmed safe");
    }
    emergencyStop_ = false;
}

void TB6612MotorDriver::shutdown() noexcept {
    if (!active_) {
        return;
    }
    safeStateNoThrow();
    active_ = false;
}

bool TB6612MotorDriver::safeStateNoThrow() noexcept {
    bool ok = true;
    const auto attempt = [&ok](auto&& action) {
        try {
            action();
        } catch (...) {
            ok = false;
        }
    };
    // STBY LOW first (driver disabled), then zero duty, then direction LOW.
    attempt([this] { gpio_.setOutput(PinRole::MotorStandby, Level::Low); });
    attempt([this] { leftPwm_.setDutyCycle(0.0); });
    attempt([this] { rightPwm_.setDutyCycle(0.0); });
    attempt([this] { gpio_.setOutput(PinRole::MotorAIn1, Level::Low); });
    attempt([this] { gpio_.setOutput(PinRole::MotorAIn2, Level::Low); });
    attempt([this] { gpio_.setOutput(PinRole::MotorBIn1, Level::Low); });
    attempt([this] { gpio_.setOutput(PinRole::MotorBIn2, Level::Low); });
    left_ = TrackState{};
    right_ = TrackState{};
    return ok;
}

MotorStatus TB6612MotorDriver::status() const {
    return MotorStatus{left_, right_, emergencyStop_, active_};
}

}  // namespace payirbot

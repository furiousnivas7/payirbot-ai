#pragma once
// TB6612FNG dual motor driver: left track = channel A (AO1/AO2, two motors in
// parallel), right track = channel B (BO1/BO2, two motors in parallel).
//
// Per channel:   IN1  IN2  PWM     result
//                 H    L   duty    forward
//                 L    H   duty    reverse
//                 L    L    0      stop (coast)          <- safe state
// Short brake (IN1 = IN2 = HIGH) is never used: IN1 and IN2 are never HIGH
// together.
//
// Speeds are fractions: 0.0 = stopped, 1.0 = full duty. Track speeds are
// signed (negative = reverse). Invalid speeds (NaN, infinity, magnitude > 1,
// or a negative value where a magnitude is expected) are rejected: the motors
// are stopped first, then InvalidSpeedError is thrown. Valid speeds above
// MotorConfig::maxSpeed are clamped to it.
//
// Phase 2 safety: this driver NEVER drives STBY HIGH. It only ever writes
// STBY LOW, so the TB6612 outputs stay disabled and no motor can move.
// Enabling the driver is a separate, later step that requires the electrical
// setup to be verified.
//
// The GPIOManager and both PWM channels must outlive the driver.

#include "payirbot/GPIOManager.h"
#include "payirbot/PwmChannel.h"

#include <stdexcept>

namespace payirbot {

class MotorDriverError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

class InvalidSpeedError : public MotorDriverError {
public:
    using MotorDriverError::MotorDriverError;
};

class EmergencyStopActiveError : public MotorDriverError {
public:
    using MotorDriverError::MotorDriverError;
};

struct MotorConfig {
    unsigned pwmFrequencyHz = 1000;   // placeholder; set per PWM backend later
    double maxSpeed = 1.0;            // speed limit in (0, 1]; higher requests are clamped
    double turnInnerRatio = 0.5;      // inner-track share of speed for gentle turns, [0, 1]
    bool invertLeft = false;          // swap forward/reverse for the left track
    bool invertRight = false;         // swap forward/reverse for the right track
};

enum class MotorDirection { Stopped, Forward, Reverse };

struct TrackState {
    MotorDirection direction = MotorDirection::Stopped;
    double duty = 0.0;     // applied PWM duty
    double speed = 0.0;    // signed logical speed after clamping (+ = forward)
};

struct MotorStatus {
    TrackState left;
    TrackState right;
    bool emergencyStopLatched = false;
    bool active = false;
};

class TB6612MotorDriver {
public:
    // Validates the config, sets both PWM frequencies, then puts everything in
    // the safe state (duty 0, direction lines LOW, STBY LOW). Throws
    // MotorDriverError (after attempting the safe state) on failure.
    TB6612MotorDriver(GPIOManager& gpio, IPwmChannel& leftPwm, IPwmChannel& rightPwm,
                      MotorConfig config = {});
    ~TB6612MotorDriver();

    TB6612MotorDriver(const TB6612MotorDriver&) = delete;
    TB6612MotorDriver& operator=(const TB6612MotorDriver&) = delete;

    // ── Movement (refused while the emergency stop is latched) ──
    void forward(double speed);
    void reverse(double speed);
    void turnLeft(double speed);     // both forward, left track slower
    void turnRight(double speed);    // both forward, right track slower
    void pivotLeft(double speed);    // left reverse, right forward
    void pivotRight(double speed);   // left forward, right reverse
    void setTrackSpeeds(double left, double right);   // signed, each in [-1, 1]

    // ── Stopping (always allowed) ──
    void stop();                     // duty 0, direction lines LOW
    void emergencyStop() noexcept;   // safe state + latch; overrides everything
    void clearEmergencyStop();       // unlatch only; motors stay stopped

    // Safe state (duty 0, direction LOW, STBY LOW), then inactive. Must run
    // before the GPIOManager releases the lines. Idempotent; never throws.
    void shutdown() noexcept;

    MotorStatus status() const;
    const MotorConfig& config() const { return config_; }

private:
    enum class Side { Left, Right };

    void requireMovable() const;
    double validateMagnitude(double speed, const char* command);
    double validateSigned(double speed, const char* command);
    void applyTracks(double left, double right);
    void applySide(Side side, double speed);
    bool safeStateNoThrow() noexcept;

    GPIOManager& gpio_;
    IPwmChannel& leftPwm_;
    IPwmChannel& rightPwm_;
    MotorConfig config_;
    TrackState left_;
    TrackState right_;
    bool emergencyStop_ = false;
    bool active_ = false;
};

const char* toString(MotorDirection direction) noexcept;

}  // namespace payirbot

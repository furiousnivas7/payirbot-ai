#pragma once
// Decides whether movement is permitted, from a stream of ObstacleDetector
// scans. Pure, deterministic state machine: no GPIO, PWM, motors, threads or
// clock. It never starts or resumes the motors; a later controller must ask
// isMovementPermitted() and act on it.
//
// Each scan is assessed as one of:
//   Fault     either side is Fault (NoEcho, StuckHigh, GpioFailure)
//   Obstacle  either side is an obstacle (detector said Obstacle, or a valid
//             distance <= thresholdCm)
//   Unknown   anything else that is not fully clear (TooClose, OutOfRange,
//             EchoTimeout, a missing distance, a repeated/skipped sequence
//             number, or invalidate() from a watchdog)
//   Clear     BOTH sides Valid, Clear, and distance strictly > thresholdCm
//
// Two causes are latched until the lock is released: "obstacle seen" and
// "fault seen". The state is derived from them:
//
//   CLEAR              lock released: movement permitted
//   SENSOR_FAULT       locked; a fault was seen since the last release
//   OBSTACLE_DETECTED  locked; an obstacle (and no fault) was seen
//   LOCKED             locked for no specific cause (startup, unknown readings)
//
// Rules:
//   - Startup: LOCKED, counter 0.
//   - Any scan that is not Clear resets the consecutive-clear counter to 0.
//     In CLEAR it revokes permission at once (SAFETY_LOCKED).
//   - A Clear scan increments the counter. When it reaches requiredClearScans
//     (3), the lock is released: CLEAR, both latches reset. The counter keeps
//     counting while CLEAR and drops to 0 on the next non-clear scan.
//   - A fault is never cleared by a single good scan: it needs the same
//     requiredClearScans consecutive Clear scans as an obstacle does.
//   - Once CLEAR, further Clear scans keep it CLEAR (no new events).
//
// Events (each emitted only on the change that causes it):
//   SAFETY_LOCKED      CLEAR -> any locked state (permission revoked)
//   OBSTACLE_DETECTED  "obstacle seen" latch goes false -> true (also when
//                      the obstacle arrives in the same scan as a fault)
//   SENSOR_FAULT       "fault seen" latch goes false -> true
//   OBSTACLE_CLEARED   on release, if an obstacle had been latched
//   SENSOR_RECOVERED   on release, if a fault had been latched
//   SAFETY_RELEASED    on every release (movement permitted again; it does
//                      NOT move the robot)
// Order within one scan: SAFETY_LOCKED, SENSOR_FAULT, OBSTACLE_DETECTED;
// on release: OBSTACLE_CLEARED, SENSOR_RECOVERED, SAFETY_RELEASED.

#include "payirbot/ObstacleDetector.h"

#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace payirbot {

class SafetyMonitorConfigError : public std::invalid_argument {
public:
    using std::invalid_argument::invalid_argument;
};

struct SafetyMonitorConfig {
    double thresholdCm = 25.0;          // should equal ObstacleConfig::thresholdCm
    unsigned requiredClearScans = 3;    // 3..50
};

void validateSafetyMonitorConfig(const SafetyMonitorConfig& config);

enum class SafetyState { Locked, Clear, ObstacleDetected, SensorFault };
enum class ScanAssessment { Clear, Obstacle, Unknown, Fault };

enum class SafetyEventType {
    SafetyLocked,
    ObstacleDetected,
    SensorFault,
    ObstacleCleared,
    SensorRecovered,
    SafetyReleased,
};

const char* toString(SafetyState state) noexcept;
const char* toString(ScanAssessment assessment) noexcept;
const char* toString(SafetyEventType type) noexcept;  // e.g. "OBSTACLE_DETECTED"

struct SafetyEvent {
    SafetyEventType type;
    std::uint64_t scanSequence = 0;   // 0 when caused by invalidate()
    SafetyState stateAfter = SafetyState::Locked;
    ScanAssessment assessment = ScanAssessment::Unknown;
    std::optional<ObstacleReport> scan;  // the scan that caused it, if any
    std::string detail;                  // which side, distance, status, reason
};

class ObstacleSafetyMonitor {
public:
    explicit ObstacleSafetyMonitor(SafetyMonitorConfig config = {});

    // Feed one complete scan; returns the events it caused (often none).
    std::vector<SafetyEvent> onScan(const ObstacleReport& report);

    // A scan that could not be obtained or is too old (e.g. a later watchdog).
    // Counts as Unknown: resets the counter and locks.
    std::vector<SafetyEvent> invalidate(const std::string& reason);

    bool isMovementPermitted() const { return state_ == SafetyState::Clear; }
    SafetyState getSafetyState() const { return state_; }
    unsigned getConsecutiveClearCount() const { return consecutiveClear_; }

    // Diagnostics
    bool obstacleLatched() const { return obstacleLatched_; }
    bool faultLatched() const { return faultLatched_; }
    std::optional<ScanAssessment> lastAssessment() const { return lastAssessment_; }
    const std::string& lastDetail() const { return lastDetail_; }
    const SafetyMonitorConfig& config() const { return config_; }

    // Assessment of one scan on its own (no sequence check).
    ScanAssessment assess(const ObstacleReport& report, std::string* detail = nullptr) const;

private:
    std::vector<SafetyEvent> apply(ScanAssessment assessment, bool obstacleSeen,
                                   const std::optional<ObstacleReport>& scan, std::uint64_t sequence,
                                   const std::string& detail);
    bool anySideObstacle(const ObstacleReport& report) const;
    SafetyState derivedLockedState() const;

    SafetyMonitorConfig config_;
    SafetyState state_ = SafetyState::Locked;
    unsigned consecutiveClear_ = 0;
    bool obstacleLatched_ = false;
    bool faultLatched_ = false;
    std::optional<std::uint64_t> lastSequence_;
    std::optional<ScanAssessment> lastAssessment_;
    std::string lastDetail_;
};

}  // namespace payirbot

#pragma once
// Combines the left and right HC-SR04 sensors into one obstacle report.
//
// scan() measures LEFT, then RIGHT, never both at once. Before every
// measurement it waits until interSensorDelay has passed since the previous
// measurement (of either sensor, including the previous scan) ended, so a
// late echo from one ping is not heard by the next sensor (crosstalk).
//
// Per side:
//   Valid and distance <= thresholdCm  -> Obstacle
//   Valid and distance >  thresholdCm  -> Clear
//   NoEcho, StuckHigh, GpioFailure     -> Fault   (sensor or wiring problem)
//   TooClose, OutOfRange, EchoTimeout  -> Unknown (no trustworthy distance)
//
// The area is clear only when BOTH sides are Clear. The overall state uses
// the worst side: Fault > Obstacle > Unknown > Clear.
//
// This class only reports. It never commands the motors and knows nothing
// about plants: an obstacle is never a plant.
//
// Blocking: one scan() takes up to 2 x (interSensorDelay + one measurement),
// about 190 ms with the defaults. Run it on its own thread in later phases.

#include "payirbot/Clock.h"
#include "payirbot/UltrasonicSensor.h"

#include <chrono>
#include <cstdint>
#include <optional>
#include <stdexcept>

namespace payirbot {

class ObstacleConfigError : public std::invalid_argument {
public:
    using std::invalid_argument::invalid_argument;
};

struct ObstacleConfig {
    double thresholdCm = 25.0;  // placeholder; tune on the robot
    std::chrono::milliseconds interSensorDelay{60};  // HC-SR04 datasheet: >= 60 ms between pings
};

enum class SideState { Clear, Obstacle, Unknown, Fault };
using AreaState = SideState;

const char* toString(SideState state) noexcept;

struct SideReport {
    SideState state = SideState::Unknown;
    UltrasonicMeasurement measurement;
};

struct ObstacleReport {
    std::uint64_t sequence = 0;  // increments every scan
    SideReport left;
    SideReport right;
    AreaState overall = AreaState::Unknown;

    bool pathClear() const { return left.state == SideState::Clear && right.state == SideState::Clear; }
    bool obstacleDetected() const {
        return left.state == SideState::Obstacle || right.state == SideState::Obstacle;
    }
};

// Throws ObstacleConfigError. The threshold must lie inside both sensors'
// valid range, otherwise it could never be measured.
void validateObstacleConfig(const ObstacleConfig& config, const UltrasonicConfig& left,
                            const UltrasonicConfig& right);

SideState classify(const UltrasonicMeasurement& measurement, double thresholdCm) noexcept;

class ObstacleDetector {
public:
    // left must be the left sensor and right the right one (checked).
    ObstacleDetector(UltrasonicSensor& left, UltrasonicSensor& right, IClock& clock, ObstacleConfig config);

    // Measures left then right. Never throws for sensor faults (they appear
    // in the report).
    ObstacleReport scan();

    const ObstacleConfig& config() const { return config_; }

private:
    UltrasonicMeasurement measureSpaced(UltrasonicSensor& sensor);

    UltrasonicSensor& left_;
    UltrasonicSensor& right_;
    IClock& clock_;
    ObstacleConfig config_;
    std::optional<IClock::Duration> lastMeasurementEnd_;
    std::uint64_t sequence_ = 0;
};

}  // namespace payirbot

#include "payirbot/ObstacleDetector.h"

#include <cmath>
#include <string>

namespace payirbot {

namespace {

int severity(SideState state) {
    switch (state) {
        case SideState::Clear: return 0;
        case SideState::Unknown: return 1;
        case SideState::Obstacle: return 2;
        case SideState::Fault: return 3;
    }
    return 3;
}

}  // namespace

const char* toString(SideState state) noexcept {
    switch (state) {
        case SideState::Clear: return "Clear";
        case SideState::Obstacle: return "Obstacle";
        case SideState::Unknown: return "Unknown";
        case SideState::Fault: return "Fault";
    }
    return "Fault";
}

void validateObstacleConfig(const ObstacleConfig& c, const UltrasonicConfig& left, const UltrasonicConfig& right) {
    if (!std::isfinite(c.thresholdCm)) {
        throw ObstacleConfigError("thresholdCm must be finite");
    }
    for (const UltrasonicConfig* s : {&left, &right}) {
        if (c.thresholdCm <= s->minDistanceCm || c.thresholdCm >= s->maxDistanceCm) {
            throw ObstacleConfigError("thresholdCm must lie strictly inside each sensor's valid range");
        }
    }
    if (c.interSensorDelay <= std::chrono::milliseconds(0) || c.interSensorDelay > std::chrono::milliseconds(1000)) {
        throw ObstacleConfigError("interSensorDelay must be 1..1000 ms");
    }
}

SideState classify(const UltrasonicMeasurement& m, double thresholdCm) noexcept {
    switch (m.status) {
        case UltrasonicStatus::Valid:
            if (!m.distanceCm) {
                return SideState::Unknown;
            }
            return *m.distanceCm <= thresholdCm ? SideState::Obstacle : SideState::Clear;
        case UltrasonicStatus::NoEcho:
        case UltrasonicStatus::StuckHigh:
        case UltrasonicStatus::GpioFailure:
            return SideState::Fault;
        case UltrasonicStatus::TooClose:
        case UltrasonicStatus::OutOfRange:
        case UltrasonicStatus::EchoTimeout:
            return SideState::Unknown;
    }
    return SideState::Fault;
}

ObstacleDetector::ObstacleDetector(UltrasonicSensor& left, UltrasonicSensor& right, IClock& clock,
                                   ObstacleConfig config)
    : left_(left), right_(right), clock_(clock), config_(config) {
    if (left_.config().trig != PinRole::UltrasonicLeftTrig || right_.config().trig != PinRole::UltrasonicRightTrig) {
        throw ObstacleConfigError("left/right sensors are swapped or the same sensor");
    }
    validateObstacleConfig(config_, left_.config(), right_.config());
}

UltrasonicMeasurement ObstacleDetector::measureSpaced(UltrasonicSensor& sensor) {
    if (lastMeasurementEnd_) {
        const IClock::Duration earliest = *lastMeasurementEnd_ + config_.interSensorDelay;
        const IClock::Duration now = clock_.now();
        if (now < earliest) {
            clock_.sleepFor(earliest - now);
        }
    }
    UltrasonicMeasurement m = sensor.measure();
    lastMeasurementEnd_ = clock_.now();
    return m;
}

ObstacleReport ObstacleDetector::scan() {
    ObstacleReport report;
    report.sequence = ++sequence_;

    report.left.measurement = measureSpaced(left_);
    report.left.state = classify(report.left.measurement, config_.thresholdCm);
    report.right.measurement = measureSpaced(right_);
    report.right.state = classify(report.right.measurement, config_.thresholdCm);

    report.overall = severity(report.left.state) >= severity(report.right.state) ? report.left.state
                                                                                : report.right.state;
    return report;
}

}  // namespace payirbot

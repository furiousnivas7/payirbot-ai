#include "payirbot/ObstacleSafetyMonitor.h"

#include <cmath>
#include <sstream>

namespace payirbot {

namespace {

constexpr unsigned kMinClearScans = 3;
constexpr unsigned kMaxClearScans = 50;

enum class SideVerdict { Clear, Obstacle, Unknown, Fault };

SideVerdict judgeSide(const SideReport& side, double thresholdCm) {
    if (side.state == SideState::Fault) {
        return SideVerdict::Fault;
    }
    const UltrasonicMeasurement& m = side.measurement;
    const bool validDistance = m.isValid() && m.distanceCm.has_value() && std::isfinite(*m.distanceCm);
    if (side.state == SideState::Obstacle || (validDistance && *m.distanceCm <= thresholdCm)) {
        return SideVerdict::Obstacle;
    }
    if (side.state == SideState::Clear && validDistance && *m.distanceCm > thresholdCm) {
        return SideVerdict::Clear;
    }
    return SideVerdict::Unknown;
}

std::string describeSide(const char* label, const SideReport& side, SideVerdict verdict) {
    std::ostringstream out;
    out << label << ' ';
    const UltrasonicMeasurement& m = side.measurement;
    switch (verdict) {
        case SideVerdict::Clear: out << "clear"; break;
        case SideVerdict::Obstacle: out << "obstacle"; break;
        case SideVerdict::Unknown: out << "unknown"; break;
        case SideVerdict::Fault: out << "sensor fault"; break;
    }
    if (m.distanceCm) {
        out.precision(1);
        out << std::fixed << " at " << *m.distanceCm << " cm";
    }
    out << " (" << toString(m.status);
    if (!m.detail.empty()) {
        out << ": " << m.detail;
    }
    out << ')';
    return out.str();
}

}  // namespace

void validateSafetyMonitorConfig(const SafetyMonitorConfig& c) {
    if (!std::isfinite(c.thresholdCm) || c.thresholdCm <= 0.0) {
        throw SafetyMonitorConfigError("thresholdCm must be finite and > 0");
    }
    if (c.requiredClearScans < kMinClearScans || c.requiredClearScans > kMaxClearScans) {
        throw SafetyMonitorConfigError("requiredClearScans must be 3..50");
    }
}

const char* toString(SafetyState state) noexcept {
    switch (state) {
        case SafetyState::Locked: return "LOCKED";
        case SafetyState::Clear: return "CLEAR";
        case SafetyState::ObstacleDetected: return "OBSTACLE_DETECTED";
        case SafetyState::SensorFault: return "SENSOR_FAULT";
    }
    return "LOCKED";
}

const char* toString(ScanAssessment assessment) noexcept {
    switch (assessment) {
        case ScanAssessment::Clear: return "Clear";
        case ScanAssessment::Obstacle: return "Obstacle";
        case ScanAssessment::Unknown: return "Unknown";
        case ScanAssessment::Fault: return "Fault";
    }
    return "Unknown";
}

const char* toString(SafetyEventType type) noexcept {
    switch (type) {
        case SafetyEventType::SafetyLocked: return "SAFETY_LOCKED";
        case SafetyEventType::ObstacleDetected: return "OBSTACLE_DETECTED";
        case SafetyEventType::SensorFault: return "SENSOR_FAULT";
        case SafetyEventType::ObstacleCleared: return "OBSTACLE_CLEARED";
        case SafetyEventType::SensorRecovered: return "SENSOR_RECOVERED";
        case SafetyEventType::SafetyReleased: return "SAFETY_RELEASED";
    }
    return "UNKNOWN";
}

ObstacleSafetyMonitor::ObstacleSafetyMonitor(SafetyMonitorConfig config) : config_(config) {
    validateSafetyMonitorConfig(config_);
}

ScanAssessment ObstacleSafetyMonitor::assess(const ObstacleReport& report, std::string* detail) const {
    const SideVerdict left = judgeSide(report.left, config_.thresholdCm);
    const SideVerdict right = judgeSide(report.right, config_.thresholdCm);
    if (detail != nullptr) {
        *detail = describeSide("left", report.left, left) + "; " + describeSide("right", report.right, right);
    }
    if (left == SideVerdict::Fault || right == SideVerdict::Fault) {
        return ScanAssessment::Fault;
    }
    if (left == SideVerdict::Obstacle || right == SideVerdict::Obstacle) {
        return ScanAssessment::Obstacle;
    }
    if (left == SideVerdict::Clear && right == SideVerdict::Clear) {
        return ScanAssessment::Clear;
    }
    return ScanAssessment::Unknown;
}

std::vector<SafetyEvent> ObstacleSafetyMonitor::onScan(const ObstacleReport& report) {
    std::string detail;
    ScanAssessment assessment = assess(report, &detail);

    // Scans must arrive in order, one after another: a repeated scan or a gap
    // means the clear scans are not consecutive. A fault or obstacle in such
    // a scan is still honoured; only "clear" is downgraded.
    const bool inSequence = !lastSequence_ || report.sequence == *lastSequence_ + 1;
    if (!inSequence && assessment == ScanAssessment::Clear) {
        assessment = ScanAssessment::Unknown;
        detail = "scan sequence " + std::to_string(report.sequence) + " does not follow " +
                 std::to_string(*lastSequence_) + "; " + detail;
    }
    if (!lastSequence_ || report.sequence > *lastSequence_) {
        lastSequence_ = report.sequence;
    }
    return apply(assessment, anySideObstacle(report), report, report.sequence, detail);
}

bool ObstacleSafetyMonitor::anySideObstacle(const ObstacleReport& report) const {
    return judgeSide(report.left, config_.thresholdCm) == SideVerdict::Obstacle ||
           judgeSide(report.right, config_.thresholdCm) == SideVerdict::Obstacle;
}

std::vector<SafetyEvent> ObstacleSafetyMonitor::invalidate(const std::string& reason) {
    return apply(ScanAssessment::Unknown, false, std::nullopt, 0, "invalidated: " + reason);
}

SafetyState ObstacleSafetyMonitor::derivedLockedState() const {
    if (faultLatched_) {
        return SafetyState::SensorFault;
    }
    if (obstacleLatched_) {
        return SafetyState::ObstacleDetected;
    }
    return SafetyState::Locked;
}

std::vector<SafetyEvent> ObstacleSafetyMonitor::apply(ScanAssessment assessment, bool obstacleSeen,
                                                      const std::optional<ObstacleReport>& scan,
                                                      std::uint64_t sequence, const std::string& detail) {
    std::vector<SafetyEvent> events;
    lastAssessment_ = assessment;
    lastDetail_ = detail;

    auto emit = [&](SafetyEventType type) {
        events.push_back(SafetyEvent{type, sequence, state_, assessment, scan, detail});
    };

    if (assessment == ScanAssessment::Clear) {
        if (consecutiveClear_ < kMaxClearScans) {
            ++consecutiveClear_;  // saturates; only "at least N" matters
        }
        if (state_ == SafetyState::Clear || consecutiveClear_ < config_.requiredClearScans) {
            return events;  // still clear, or not enough clear scans yet
        }
        const bool hadObstacle = obstacleLatched_;
        const bool hadFault = faultLatched_;
        obstacleLatched_ = false;
        faultLatched_ = false;
        state_ = SafetyState::Clear;
        if (hadObstacle) {
            emit(SafetyEventType::ObstacleCleared);
        }
        if (hadFault) {
            emit(SafetyEventType::SensorRecovered);
        }
        emit(SafetyEventType::SafetyReleased);
        return events;
    }

    // Anything else: lock (or stay locked) and restart the count.
    consecutiveClear_ = 0;
    const bool wasClear = state_ == SafetyState::Clear;
    const bool newFault = assessment == ScanAssessment::Fault && !faultLatched_;
    const bool newObstacle = obstacleSeen && !obstacleLatched_;
    faultLatched_ = faultLatched_ || assessment == ScanAssessment::Fault;
    obstacleLatched_ = obstacleLatched_ || newObstacle;
    state_ = derivedLockedState();

    if (wasClear) {
        emit(SafetyEventType::SafetyLocked);
    }
    if (newFault) {
        emit(SafetyEventType::SensorFault);
    }
    if (newObstacle) {
        emit(SafetyEventType::ObstacleDetected);
    }
    return events;
}

}  // namespace payirbot

#include "payirbot/LineFollower.h"

#include <algorithm>
#include <cmath>
#include <string>

namespace payirbot {

namespace {

bool finite(double value) {
    return std::isfinite(value);
}

double clampSpeed(double value, double maxSpeed) {
    return std::clamp(value, 0.0, maxSpeed);
}

// Number of separate groups of adjacent active sensors.
unsigned groupCount(const LineReading& reading) {
    unsigned groups = 0;
    bool previous = false;
    for (const bool on : reading.active) {
        if (on && !previous) {
            ++groups;
        }
        previous = on;
    }
    return groups;
}

}  // namespace

const char* toString(LineStatus status) noexcept {
    switch (status) {
        case LineStatus::Detected:
            return "DETECTED";
        case LineStatus::Ambiguous:
            return "AMBIGUOUS";
        default:
            return "LOST";
    }
}

const char* toString(AmbiguityReason reason) noexcept {
    switch (reason) {
        case AmbiguityReason::AllActive:
            return "ALL_ACTIVE";
        case AmbiguityReason::NonContiguous:
            return "NON_CONTIGUOUS";
        case AmbiguityReason::TooWide:
            return "TOO_WIDE";
        default:
            return "NONE";
    }
}

void validateLineFollowerConfig(const LineFollowerConfig& config) {
    const auto fail = [](const std::string& message) {
        throw LineFollowerConfigError("line follower config: " + message);
    };
    for (std::size_t i = 0; i < kLineSensorCount; ++i) {
        if (!finite(config.weights[i])) {
            fail("weights must be finite numbers");
        }
        if (i > 0 && !(config.weights[i] > config.weights[i - 1])) {
            fail("weights must increase strictly from left to right");
        }
    }
    if (!finite(config.maxSpeed) || config.maxSpeed <= 0.0 || config.maxSpeed > 1.0) {
        fail("maxSpeed must be in (0, 1]");
    }
    if (!finite(config.baseSpeed) || config.baseSpeed <= 0.0 || config.baseSpeed > config.maxSpeed) {
        fail("baseSpeed must be in (0, maxSpeed]");
    }
    if (!finite(config.correctionGain) || config.correctionGain < 0.0) {
        fail("correctionGain must be a finite number >= 0");
    }
    if (config.maxLineWidth < 1 || config.maxLineWidth > kLineSensorCount - 1) {
        fail("maxLineWidth must be between 1 and 4");
    }
    if (!finite(config.searchSpeed) || config.searchSpeed <= 0.0 || config.searchSpeed > config.maxSpeed) {
        fail("searchSpeed must be in (0, maxSpeed]");
    }
    if (config.maxSearchCycles < 1) {
        fail("maxSearchCycles must be >= 1");
    }
}

LineFollower::LineFollower(LineFollowerConfig config) : config_(config) {
    validateLineFollowerConfig(config_);
}

void LineFollower::reset() {
    lastSeenError_ = 0.0;
    haveLastSeen_ = false;
    consecutiveLost_ = 0;
}

LineFollowResult LineFollower::update(const LineReading& reading) {
    LineFollowResult result;
    result.activeCount = reading.activeCount();
    result.pattern = reading.mask();

    // ── Nothing seen: line lost ──
    if (result.activeCount == 0) {
        ++consecutiveLost_;
        result.status = LineStatus::Lost;
        result.consecutiveLost = consecutiveLost_;

        const bool search = config_.lineLostPolicy == LineLostPolicy::SearchTowardLastSeen &&
                            haveLastSeen_ && lastSeenError_ != 0.0 &&
                            consecutiveLost_ <= config_.maxSearchCycles;
        if (search) {
            // Pivot toward the side the line was last seen on.
            result.searching = true;
            result.leftSpeed = lastSeenError_ > 0.0 ? config_.searchSpeed : 0.0;
            result.rightSpeed = lastSeenError_ > 0.0 ? 0.0 : config_.searchSpeed;
        }
        return result;   // otherwise speeds stay 0
    }

    consecutiveLost_ = 0;

    // ── Patterns that are not a single plain line: stop ──
    if (result.activeCount == kLineSensorCount) {
        result.status = LineStatus::Ambiguous;
        result.ambiguity = AmbiguityReason::AllActive;
        return result;
    }
    if (groupCount(reading) > 1) {
        result.status = LineStatus::Ambiguous;
        result.ambiguity = AmbiguityReason::NonContiguous;
        return result;
    }
    if (result.activeCount > config_.maxLineWidth) {
        result.status = LineStatus::Ambiguous;
        result.ambiguity = AmbiguityReason::TooWide;
        return result;
    }

    // ── One contiguous line: weighted position and correction ──
    double sum = 0.0;
    for (std::size_t i = 0; i < kLineSensorCount; ++i) {
        if (reading.active[i]) {
            sum += config_.weights[i];
        }
    }
    result.status = LineStatus::Detected;
    result.position = sum / static_cast<double>(result.activeCount);
    result.error = result.position - config_.weights[kLineSensorCount / 2];   // target: middle sensor
    result.correction = config_.correctionGain * result.error;
    result.leftSpeed = clampSpeed(config_.baseSpeed + result.correction, config_.maxSpeed);
    result.rightSpeed = clampSpeed(config_.baseSpeed - result.correction, config_.maxSpeed);

    lastSeenError_ = result.error;
    haveLastSeen_ = true;
    return result;
}

}  // namespace payirbot

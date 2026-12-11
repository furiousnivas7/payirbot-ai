#pragma once
// Line-following decision logic: turns a LineReading into suggested left and
// right track speeds. Pure calculation; it drives nothing. Connecting it to
// TB6612MotorDriver and running it in a control loop is a later phase.
//
// Position: weighted average of the active sensors' weights (default -2, -1,
// 0, +1, +2, left to right). Error = position - weight of the middle sensor
// (0 with the default weights). Positive error
// means the line is to the right, so the robot steers right:
//     left  = baseSpeed + correctionGain * error
//     right = baseSpeed - correctionGain * error
// each clamped to [0, maxSpeed] (forward only; no reverse correction).
//
// Only one contiguous group of 1 .. maxLineWidth active sensors counts as a
// line. Everything else requests zero speed:
//   - no sensor active          -> Lost (then the line-lost policy applies)
//   - all sensors active        -> Ambiguous (could be a junction, a cross
//                                  marker or a wide dark area; NOT assumed to
//                                  be a line, and NOT treated as a plant)
//   - split groups (e.g. 10001) -> Ambiguous
//   - group wider than allowed  -> Ambiguous
//
// The default numbers are safe starting points, not tuned values: tune
// baseSpeed and correctionGain on the real robot at low speed.

#include "payirbot/LineSensorArray.h"

#include <array>
#include <cstdint>
#include <stdexcept>

namespace payirbot {

class LineFollowerConfigError : public std::invalid_argument {
public:
    using std::invalid_argument::invalid_argument;
};

enum class LineLostPolicy {
    Stop,                     // request zero speed (safe default)
    SearchTowardLastSeen,     // pivot slowly toward the side the line was last
                              // seen on, for at most maxSearchCycles calls
};

struct LineFollowerConfig {
    std::array<double, kLineSensorCount> weights{{-2.0, -1.0, 0.0, 1.0, 2.0}};
    double baseSpeed = 0.25;       // (0, maxSpeed]
    double correctionGain = 0.10;  // speed change per unit of error, >= 0
    double maxSpeed = 0.40;        // (0, 1]
    unsigned maxLineWidth = 3;     // widest contiguous group accepted as a line, 1 .. 4
    LineLostPolicy lineLostPolicy = LineLostPolicy::Stop;
    double searchSpeed = 0.15;     // (0, maxSpeed]; used only by SearchTowardLastSeen
    unsigned maxSearchCycles = 20; // >= 1; search stops after this many lost readings
};

enum class LineStatus { Detected, Lost, Ambiguous };

enum class AmbiguityReason { None, AllActive, NonContiguous, TooWide };

struct LineFollowResult {
    LineStatus status = LineStatus::Lost;
    AmbiguityReason ambiguity = AmbiguityReason::None;
    double position = 0.0;       // weighted position; meaningful only when Detected
    double error = 0.0;          // position - middle weight; 0 unless Detected
    double correction = 0.0;     // correctionGain * error (before clamping)
    double leftSpeed = 0.0;      // suggested, always in [0, maxSpeed]
    double rightSpeed = 0.0;
    bool searching = false;      // speeds come from the line-lost search
    unsigned activeCount = 0;
    std::uint8_t pattern = 0;    // left-to-right mask, bit 4 = leftmost
    unsigned consecutiveLost = 0;
};

class LineFollower {
public:
    // Throws LineFollowerConfigError for an invalid config.
    explicit LineFollower(LineFollowerConfig config = {});

    // Deterministic: the result depends only on the config, the reading and
    // the history since construction / reset() (needed for the search policy).
    LineFollowResult update(const LineReading& reading);

    // Forget the line history (last seen side, lost counter).
    void reset();

    const LineFollowerConfig& config() const { return config_; }

private:
    LineFollowerConfig config_;
    double lastSeenError_ = 0.0;
    bool haveLastSeen_ = false;
    unsigned consecutiveLost_ = 0;
};

void validateLineFollowerConfig(const LineFollowerConfig& config);
const char* toString(LineStatus status) noexcept;
const char* toString(AmbiguityReason reason) noexcept;

}  // namespace payirbot

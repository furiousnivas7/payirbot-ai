#pragma once
// Five-channel IR line sensor (inputs IR_S1 ... IR_S5 from kPinMap).
//
// Reads through the existing GPIOManager, which owns the lines; this class
// never claims, configures or writes a GPIO line.
//
// Nothing about the physical sensor is assumed:
//   - polarity (does "line seen" read HIGH or LOW?) has no default and must be
//     set explicitly after checking the module on the robot
//   - which end S1 is on (left or right, looking forward) is configurable
// Electrical compatibility (the module must present 3.3 V logic to the Pi) is
// a separate hardware check and is not something software can verify.

#include "payirbot/GPIOManager.h"

#include <array>
#include <cstdint>
#include <optional>
#include <stdexcept>

namespace payirbot {

inline constexpr std::size_t kLineSensorCount = 5;

enum class SensorPolarity {
    ActiveHigh,   // line seen = input HIGH
    ActiveLow,    // line seen = input LOW
};

class LineSensorError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

class LineSensorConfigError : public LineSensorError {
public:
    using LineSensorError::LineSensorError;
};

struct LineSensorConfig {
    std::optional<SensorPolarity> polarity;   // required: no default on purpose
    bool s1IsLeftmost = true;                 // false: S1 is on the right
};

struct LineReading {
    // Index 0 = leftmost sensor, 4 = rightmost (looking in the direction of travel).
    std::array<bool, kLineSensorCount> active{};
    // Raw input levels by channel: index 0 = S1 ... index 4 = S5.
    std::array<Level, kLineSensorCount> rawByChannel{};

    unsigned activeCount() const;
    // Bit 4 = leftmost ... bit 0 = rightmost, e.g. 0b00100 = centre only.
    std::uint8_t mask() const;
};

// Builds a reading from a left-to-right mask (bit 4 = leftmost). For tests
// and diagnostics; raw levels are left at LOW.
LineReading lineReadingFromMask(std::uint8_t mask);

class LineSensorArray {
public:
    // Throws LineSensorConfigError for an invalid config.
    LineSensorArray(GPIOManager& gpio, LineSensorConfig config);

    // Reads all five channels. Throws LineSensorError (naming the channel)
    // if any read fails; a partial reading is never returned.
    LineReading read();

    const LineSensorConfig& config() const { return config_; }

private:
    GPIOManager& gpio_;
    LineSensorConfig config_;
    SensorPolarity polarity_;
};

void validateLineSensorConfig(const LineSensorConfig& config);

}  // namespace payirbot

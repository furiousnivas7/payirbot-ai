#include "payirbot/LineSensorArray.h"

#include <exception>
#include <string>

namespace payirbot {

namespace {

constexpr std::array<PinRole, kLineSensorCount> kChannels{{
    PinRole::IrS1, PinRole::IrS2, PinRole::IrS3, PinRole::IrS4, PinRole::IrS5,
}};

}  // namespace

unsigned LineReading::activeCount() const {
    unsigned count = 0;
    for (const bool on : active) {
        count += on ? 1U : 0U;
    }
    return count;
}

std::uint8_t LineReading::mask() const {
    unsigned bits = 0;
    for (std::size_t i = 0; i < kLineSensorCount; ++i) {
        if (active[i]) {
            bits |= 1U << (kLineSensorCount - 1 - i);
        }
    }
    return static_cast<std::uint8_t>(bits);
}

LineReading lineReadingFromMask(std::uint8_t mask) {
    LineReading reading;
    for (std::size_t i = 0; i < kLineSensorCount; ++i) {
        reading.active[i] = ((mask >> (kLineSensorCount - 1 - i)) & 1U) != 0;
    }
    return reading;
}

void validateLineSensorConfig(const LineSensorConfig& config) {
    if (!config.polarity) {
        throw LineSensorConfigError(
            "line sensor config: polarity must be set explicitly (ActiveHigh or ActiveLow) "
            "after checking the sensor module");
    }
}

LineSensorArray::LineSensorArray(GPIOManager& gpio, LineSensorConfig config)
    : gpio_(gpio), config_(config), polarity_(SensorPolarity::ActiveHigh) {
    validateLineSensorConfig(config_);
    polarity_ = *config_.polarity;
}

LineReading LineSensorArray::read() {
    LineReading reading;
    for (std::size_t channel = 0; channel < kLineSensorCount; ++channel) {
        const PinRole role = kChannels[channel];
        Level level = Level::Low;
        try {
            level = gpio_.readInput(role);
        } catch (const std::exception& error) {
            throw LineSensorError(std::string("line sensor ") + pinFor(role).name +
                                  " could not be read: " + error.what());
        }
        reading.rawByChannel[channel] = level;

        const bool seen = (polarity_ == SensorPolarity::ActiveHigh) ? level == Level::High
                                                                     : level == Level::Low;
        const std::size_t position = config_.s1IsLeftmost ? channel : kLineSensorCount - 1 - channel;
        reading.active[position] = seen;
    }
    return reading;
}

}  // namespace payirbot

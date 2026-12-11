#include "TestHarness.h"

#include "payirbot/GPIOManager.h"
#include "payirbot/LineSensorArray.h"
#include "payirbot/MockGpioBackend.h"

#include <array>

using namespace payirbot;
using Op = MockGpioBackend::Op;

namespace {

constexpr std::array<PinRole, 5> kIr{{PinRole::IrS1, PinRole::IrS2, PinRole::IrS3, PinRole::IrS4, PinRole::IrS5}};

struct Rig {
    MockGpioBackend gpio;
    GPIOManager manager{gpio};

    void setChannel(std::size_t channel, Level level) { gpio.setInputLevel(pinFor(kIr[channel]).bcm, level); }
    void setAll(Level level) {
        for (std::size_t c = 0; c < 5; ++c) {
            setChannel(c, level);
        }
    }
};

LineSensorConfig config(SensorPolarity polarity, bool s1IsLeftmost = true) {
    LineSensorConfig c;
    c.polarity = polarity;
    c.s1IsLeftmost = s1IsLeftmost;
    return c;
}

}  // namespace

TEST_CASE("line sensor: polarity must be configured explicitly") {
    Rig rig;
    CHECK_THROWS_AS(LineSensorArray(rig.manager, LineSensorConfig{}), LineSensorConfigError);
    CHECK_THROWS_AS(validateLineSensorConfig(LineSensorConfig{}), LineSensorConfigError);
    CHECK_NOTHROW(LineSensorArray(rig.manager, config(SensorPolarity::ActiveLow)));
}

TEST_CASE("line sensor: active-high reads HIGH as line seen") {
    Rig rig;
    LineSensorArray sensors(rig.manager, config(SensorPolarity::ActiveHigh));
    rig.setAll(Level::Low);
    CHECK(sensors.read().activeCount() == 0u);
    rig.setAll(Level::High);
    CHECK(sensors.read().activeCount() == 5u);
}

TEST_CASE("line sensor: active-low reads LOW as line seen") {
    Rig rig;
    LineSensorArray sensors(rig.manager, config(SensorPolarity::ActiveLow));
    rig.setAll(Level::High);
    CHECK(sensors.read().activeCount() == 0u);
    rig.setAll(Level::Low);
    CHECK(sensors.read().activeCount() == 5u);
}

TEST_CASE("line sensor: each channel maps to its position (S1 leftmost)") {
    for (std::size_t channel = 0; channel < 5; ++channel) {
        Rig rig;
        LineSensorArray sensors(rig.manager, config(SensorPolarity::ActiveHigh));
        rig.setAll(Level::Low);
        rig.setChannel(channel, Level::High);
        const LineReading reading = sensors.read();
        CHECK(reading.activeCount() == 1u);
        CHECK(reading.active[channel]);
        CHECK(reading.rawByChannel[channel] == Level::High);
        CHECK(reading.mask() == (1u << (4 - channel)));
    }
}

TEST_CASE("line sensor: S1-on-the-right reverses the order but not the raw channels") {
    Rig rig;
    LineSensorArray sensors(rig.manager, config(SensorPolarity::ActiveHigh, /*s1IsLeftmost=*/false));
    rig.setAll(Level::Low);
    rig.setChannel(0, Level::High);   // S1
    const LineReading reading = sensors.read();
    CHECK(reading.active[4]);         // rightmost position
    CHECK(!reading.active[0]);
    CHECK(reading.rawByChannel[0] == Level::High);
    CHECK(reading.mask() == 0b00001);
}

TEST_CASE("line sensor: read failure is reported with the channel name, no partial reading") {
    Rig rig;
    LineSensorArray sensors(rig.manager, config(SensorPolarity::ActiveHigh));
    rig.gpio.failReadOf(pinFor(PinRole::IrS4).bcm);
    bool threw = false;
    try {
        (void)sensors.read();
    } catch (const LineSensorError& error) {
        threw = true;
        CHECK(std::string(error.what()).find("IR_S4") != std::string::npos);
    }
    CHECK(threw);
}

TEST_CASE("line sensor: reading after GPIO shutdown fails safely") {
    Rig rig;
    LineSensorArray sensors(rig.manager, config(SensorPolarity::ActiveLow));
    rig.manager.shutdown();
    CHECK_THROWS_AS(sensors.read(), LineSensorError);
}

TEST_CASE("line sensor: uses the existing GPIO owner and never writes or claims") {
    Rig rig;
    const std::size_t claimsBefore = rig.gpio.claimedCount();
    const std::size_t eventsBefore = rig.gpio.events().size();
    LineSensorArray sensors(rig.manager, config(SensorPolarity::ActiveHigh));
    for (int i = 0; i < 3; ++i) {
        (void)sensors.read();
    }
    CHECK(rig.gpio.claimedCount() == claimsBefore);
    for (std::size_t i = eventsBefore; i < rig.gpio.events().size(); ++i) {
        CHECK(rig.gpio.events()[i].op == Op::Read);
    }
    CHECK(rig.gpio.events().size() == eventsBefore + 15);   // 3 reads x 5 channels
    CHECK(!rig.gpio.wasEverHigh(pinFor(PinRole::MotorStandby).bcm));
}

TEST_CASE("line sensor: mask helpers round-trip") {
    for (unsigned mask = 0; mask < 32; ++mask) {
        CHECK(lineReadingFromMask(static_cast<std::uint8_t>(mask)).mask() == mask);
    }
    CHECK(lineReadingFromMask(0b10000).active[0]);
    CHECK(lineReadingFromMask(0b00001).active[4]);
}

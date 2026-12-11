#include "TestHarness.h"

#include "payirbot/GPIOManager.h"
#include "payirbot/MockGpioBackend.h"

#include <cstddef>

using namespace payirbot;
using Op = MockGpioBackend::Op;

namespace {

const unsigned kStby = pinFor(PinRole::MotorStandby).bcm;

bool isMotorRole(PinRole role) {
    switch (role) {
        case PinRole::MotorStandby:
        case PinRole::MotorPwmA:
        case PinRole::MotorPwmB:
        case PinRole::MotorAIn1:
        case PinRole::MotorAIn2:
        case PinRole::MotorBIn1:
        case PinRole::MotorBIn2:
            return true;
        default:
            return false;
    }
}

void checkNoLineEverHigh(const MockGpioBackend& gpio) {
    for (const auto& pin : kPinMap) {
        CHECK(!gpio.wasEverHigh(pin.bcm));
    }
}

void checkAllOutputsLow(const MockGpioBackend& gpio) {
    for (const auto& pin : kPinMap) {
        if (pin.direction == PinDirection::Output) {
            CHECK(gpio.levelOf(pin.bcm) == Level::Low);
        }
    }
}

}  // namespace

TEST_CASE("gpio manager: claims every line with all outputs LOW") {
    MockGpioBackend gpio;
    GPIOManager manager(gpio);
    CHECK(manager.isActive());
    CHECK(gpio.claimedCount() == kPinMap.size());
    for (const auto& pin : kPinMap) {
        CHECK(manager.owns(pin.role));
        CHECK(gpio.isOutput(pin.bcm) == (pin.direction == PinDirection::Output));
    }
    checkAllOutputsLow(gpio);
    checkNoLineEverHigh(gpio);
}

TEST_CASE("gpio manager: STBY is claimed first, LOW, before any other line") {
    MockGpioBackend gpio;
    GPIOManager manager(gpio);
    const auto& events = gpio.events();
    CHECK(!events.empty());
    CHECK(events.front().op == Op::ClaimOutput);
    CHECK(events.front().line == kStby);
    CHECK(events.front().level == Level::Low);
}

TEST_CASE("gpio manager: every output is claimed LOW, motor lines before sensors") {
    const auto order = GPIOManager::claimOrder();
    CHECK(order.size() == kPinMap.size());
    CHECK(order.front().role == PinRole::MotorStandby);

    std::size_t lastMotor = 0;
    std::size_t firstNonMotor = order.size();
    for (std::size_t i = 0; i < order.size(); ++i) {
        if (isMotorRole(order[i].role)) {
            lastMotor = i;
        } else if (firstNonMotor == order.size()) {
            firstNonMotor = i;
        }
    }
    CHECK(lastMotor < firstNonMotor);

    MockGpioBackend gpio;
    GPIOManager manager(gpio);
    for (const auto& event : gpio.events()) {
        if (event.op == Op::ClaimOutput) {
            CHECK(event.level == Level::Low);
        }
    }
}

TEST_CASE("gpio manager: STBY HIGH is refused while motor power is locked") {
    MockGpioBackend gpio;
    GPIOManager manager(gpio);
    if (!GPIOManager::kMotorPowerAllowed) {
        CHECK_THROWS_AS(manager.setOutput(PinRole::MotorStandby, Level::High), MotorPowerLockedError);
        CHECK(gpio.levelOf(kStby) == Level::Low);
        CHECK(!gpio.wasEverHigh(kStby));
    }
    CHECK_NOTHROW(manager.setOutput(PinRole::MotorStandby, Level::Low));
    CHECK(!gpio.wasEverHigh(kStby));
}

TEST_CASE("gpio manager: build keeps motor power locked by default") {
    // Phase 1 must be built with PAYIRBOT_ALLOW_MOTOR_POWER=OFF.
    CHECK(!GPIOManager::kMotorPowerAllowed);
}

TEST_CASE("gpio manager: rejects writes to inputs and reads of outputs") {
    MockGpioBackend gpio;
    GPIOManager manager(gpio);
    CHECK_THROWS_AS(manager.setOutput(PinRole::IrS1, Level::High), GpioError);
    CHECK_THROWS_AS(manager.readInput(PinRole::MotorAIn1), GpioError);
    gpio.setInputLevel(pinFor(PinRole::IrS3).bcm, Level::High);
    CHECK(manager.readInput(PinRole::IrS3) == Level::High);
}

TEST_CASE("gpio manager: failed claim rolls back everything") {
    MockGpioBackend gpio;
    gpio.failClaimOf(pinFor(PinRole::IrS3).bcm);   // late in the claim order
    CHECK_THROWS_AS(GPIOManager{gpio}, GpioError);
    CHECK(gpio.claimedCount() == 0);
    checkAllOutputsLow(gpio);
    checkNoLineEverHigh(gpio);
}

TEST_CASE("gpio manager: line owned by another process is reported as busy") {
    MockGpioBackend gpio;
    gpio.markBusy(pinFor(PinRole::UltrasonicLeftTrig).bcm);
    CHECK_THROWS_AS(GPIOManager{gpio}, GpioBusyError);
    CHECK(gpio.claimedCount() == 0);
}

TEST_CASE("gpio manager: a second owner of the same lines is refused") {
    MockGpioBackend gpio;
    GPIOManager first(gpio);
    CHECK_THROWS_AS(GPIOManager{gpio}, GpioBusyError);
    CHECK(first.isActive());
    CHECK(gpio.claimedCount() == kPinMap.size());   // first owner untouched
}

TEST_CASE("gpio manager: shutdown drives STBY LOW first, then all outputs, then releases") {
    MockGpioBackend gpio;
    GPIOManager manager(gpio);
    manager.setOutput(PinRole::UltrasonicLeftTrig, Level::High);
    manager.setOutput(PinRole::MotorAIn1, Level::High);
    const std::size_t before = gpio.events().size();

    manager.shutdown();

    const auto& events = gpio.events();
    CHECK(events.size() > before);
    CHECK(events[before].op == Op::Write);
    CHECK(events[before].line == kStby);
    CHECK(events[before].level == Level::Low);

    bool sawRelease = false;
    for (std::size_t i = before; i < events.size(); ++i) {
        if (events[i].op == Op::Release) {
            sawRelease = true;
        } else {
            CHECK(!sawRelease);   // no write after the first release
        }
    }
    checkAllOutputsLow(gpio);
    CHECK(gpio.claimedCount() == 0);
    CHECK(!manager.isActive());
    CHECK(manager.shutdownErrors().empty());
    CHECK(!gpio.wasEverHigh(kStby));
}

TEST_CASE("gpio manager: shutdown is idempotent and blocks further use") {
    MockGpioBackend gpio;
    GPIOManager manager(gpio);
    manager.shutdown();
    const std::size_t events = gpio.events().size();
    manager.shutdown();
    CHECK(gpio.events().size() == events);
    CHECK_THROWS_AS(manager.setOutput(PinRole::MotorAIn1, Level::Low), GpioError);
    CHECK_THROWS_AS(manager.readInput(PinRole::IrS1), GpioError);
}

TEST_CASE("gpio manager: destructor releases every line safely (RAII)") {
    MockGpioBackend gpio;
    {
        GPIOManager manager(gpio);
        manager.setOutput(PinRole::ServoSignal, Level::High);
        CHECK(gpio.claimedCount() == kPinMap.size());
    }
    CHECK(gpio.claimedCount() == 0);
    checkAllOutputsLow(gpio);
}

TEST_CASE("gpio manager: shutdown continues past a failing line") {
    MockGpioBackend gpio;
    GPIOManager manager(gpio);
    manager.setOutput(PinRole::MotorBIn1, Level::High);
    gpio.failWriteOf(pinFor(PinRole::MotorAIn1).bcm);

    CHECK_NOTHROW(manager.shutdown());

    CHECK(manager.shutdownErrors().size() == 1);
    CHECK(gpio.levelOf(kStby) == Level::Low);
    CHECK(gpio.levelOf(pinFor(PinRole::MotorBIn1).bcm) == Level::Low);
    CHECK(gpio.claimedCount() == 0);
}

TEST_CASE("gpio manager: driveAllOutputsSafe sets outputs LOW and keeps ownership") {
    MockGpioBackend gpio;
    GPIOManager manager(gpio);
    manager.setOutput(PinRole::MotorPwmA, Level::High);
    manager.setOutput(PinRole::UltrasonicRightTrig, Level::High);
    manager.driveAllOutputsSafe();
    checkAllOutputsLow(gpio);
    CHECK(gpio.claimedCount() == kPinMap.size());
    CHECK(manager.isActive());
}

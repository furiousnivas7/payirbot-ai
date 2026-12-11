#include "TestHarness.h"

#include "payirbot/GPIOManager.h"
#include "payirbot/MockGpioBackend.h"
#include "payirbot/MockPwmChannel.h"
#include "payirbot/TB6612MotorDriver.h"

#include <cmath>
#include <limits>
#include <map>

using namespace payirbot;
using Op = MockGpioBackend::Op;

namespace {

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kInf = std::numeric_limits<double>::infinity();

// Mock hardware: GPIO lines + two PWM channels. Declared in this order so the
// GPIOManager is destroyed after any driver created on top of it.
struct Rig {
    MockGpioBackend gpio;
    GPIOManager manager{gpio};
    MockPwmChannel leftPwm{"PWMA"};
    MockPwmChannel rightPwm{"PWMB"};

    Level level(PinRole role) const { return gpio.levelOf(pinFor(role).bcm); }
};

bool near(double a, double b) {
    return std::fabs(a - b) < 1e-9;
}

void checkLeftPins(const Rig& rig, Level in1, Level in2) {
    CHECK(rig.level(PinRole::MotorAIn1) == in1);
    CHECK(rig.level(PinRole::MotorAIn2) == in2);
}

void checkRightPins(const Rig& rig, Level in1, Level in2) {
    CHECK(rig.level(PinRole::MotorBIn1) == in1);
    CHECK(rig.level(PinRole::MotorBIn2) == in2);
}

void checkSafeState(const Rig& rig) {
    CHECK(rig.leftPwm.dutyCycle() == 0.0);
    CHECK(rig.rightPwm.dutyCycle() == 0.0);
    checkLeftPins(rig, Level::Low, Level::Low);
    checkRightPins(rig, Level::Low, Level::Low);
    CHECK(rig.level(PinRole::MotorStandby) == Level::Low);
}

// Replays every GPIO write and fails if IN1 and IN2 of a channel were ever
// HIGH at the same time.
void checkInputsNeverBothHigh(const MockGpioBackend& gpio) {
    const unsigned a1 = pinFor(PinRole::MotorAIn1).bcm;
    const unsigned a2 = pinFor(PinRole::MotorAIn2).bcm;
    const unsigned b1 = pinFor(PinRole::MotorBIn1).bcm;
    const unsigned b2 = pinFor(PinRole::MotorBIn2).bcm;
    std::map<unsigned, Level> levels;
    for (const auto& event : gpio.events()) {
        if (event.op == Op::ClaimOutput || event.op == Op::Write) {
            levels[event.line] = event.level;
        }
        CHECK(!(levels[a1] == Level::High && levels[a2] == Level::High));
        CHECK(!(levels[b1] == Level::High && levels[b2] == Level::High));
    }
}

void checkStbyNeverHigh(const Rig& rig) {
    CHECK(!rig.gpio.wasEverHigh(pinFor(PinRole::MotorStandby).bcm));
}

}  // namespace

// ── Construction / defaults ──────────────────────────────────────────────

TEST_CASE("motor driver: starts in the safe state with PWM frequency set") {
    Rig rig;
    TB6612MotorDriver motors(rig.manager, rig.leftPwm, rig.rightPwm);
    checkSafeState(rig);
    CHECK(rig.leftPwm.frequencyHz() == 1000u);
    CHECK(rig.rightPwm.frequencyHz() == 1000u);
    const auto status = motors.status();
    CHECK(status.active);
    CHECK(!status.emergencyStopLatched);
    CHECK(status.left.direction == MotorDirection::Stopped);
    CHECK(status.right.direction == MotorDirection::Stopped);
    CHECK(!rig.leftPwm.wasEverNonZero());
    CHECK(!rig.rightPwm.wasEverNonZero());
}

TEST_CASE("motor driver: invalid configuration is rejected") {
    Rig rig;
    MotorConfig zeroMax;
    zeroMax.maxSpeed = 0.0;
    MotorConfig overMax;
    overMax.maxSpeed = 1.5;
    MotorConfig nanMax;
    nanMax.maxSpeed = kNaN;
    MotorConfig badRatio;
    badRatio.turnInnerRatio = 2.0;
    MotorConfig zeroFreq;
    zeroFreq.pwmFrequencyHz = 0;
    MotorConfig tooFast;
    tooFast.pwmFrequencyHz = 200000;   // beyond what the PWM channel accepts

    for (const auto& config : {zeroMax, overMax, nanMax, badRatio, zeroFreq, tooFast}) {
        CHECK_THROWS_AS(TB6612MotorDriver(rig.manager, rig.leftPwm, rig.rightPwm, config), MotorDriverError);
    }
    checkSafeState(rig);
}

TEST_CASE("motor driver: needs active GPIO") {
    Rig rig;
    rig.manager.shutdown();
    CHECK_THROWS_AS(TB6612MotorDriver(rig.manager, rig.leftPwm, rig.rightPwm), MotorDriverError);
}

// ── Directions ───────────────────────────────────────────────────────────

TEST_CASE("motor driver: forward drives both tracks forward") {
    Rig rig;
    TB6612MotorDriver motors(rig.manager, rig.leftPwm, rig.rightPwm);
    motors.forward(0.6);
    checkLeftPins(rig, Level::High, Level::Low);
    checkRightPins(rig, Level::High, Level::Low);
    CHECK(near(rig.leftPwm.dutyCycle(), 0.6));
    CHECK(near(rig.rightPwm.dutyCycle(), 0.6));
    CHECK(motors.status().left.direction == MotorDirection::Forward);
    CHECK(motors.status().right.direction == MotorDirection::Forward);
}

TEST_CASE("motor driver: reverse drives both tracks backward") {
    Rig rig;
    TB6612MotorDriver motors(rig.manager, rig.leftPwm, rig.rightPwm);
    motors.reverse(0.4);
    checkLeftPins(rig, Level::Low, Level::High);
    checkRightPins(rig, Level::Low, Level::High);
    CHECK(near(rig.leftPwm.dutyCycle(), 0.4));
    CHECK(near(rig.rightPwm.dutyCycle(), 0.4));
    CHECK(near(motors.status().left.speed, -0.4));
}

TEST_CASE("motor driver: gentle turns slow the inner track") {
    Rig rig;
    MotorConfig config;
    config.turnInnerRatio = 0.25;
    TB6612MotorDriver motors(rig.manager, rig.leftPwm, rig.rightPwm, config);

    motors.turnLeft(0.8);
    checkLeftPins(rig, Level::High, Level::Low);
    checkRightPins(rig, Level::High, Level::Low);
    CHECK(near(rig.leftPwm.dutyCycle(), 0.2));
    CHECK(near(rig.rightPwm.dutyCycle(), 0.8));

    motors.turnRight(0.8);
    CHECK(near(rig.leftPwm.dutyCycle(), 0.8));
    CHECK(near(rig.rightPwm.dutyCycle(), 0.2));
}

TEST_CASE("motor driver: pivot turns run the tracks in opposite directions") {
    Rig rig;
    TB6612MotorDriver motors(rig.manager, rig.leftPwm, rig.rightPwm);

    motors.pivotLeft(0.5);
    checkLeftPins(rig, Level::Low, Level::High);
    checkRightPins(rig, Level::High, Level::Low);
    CHECK(near(rig.leftPwm.dutyCycle(), 0.5));
    CHECK(near(rig.rightPwm.dutyCycle(), 0.5));

    motors.pivotRight(0.5);
    checkLeftPins(rig, Level::High, Level::Low);
    checkRightPins(rig, Level::Low, Level::High);
    checkInputsNeverBothHigh(rig.gpio);
}

TEST_CASE("motor driver: stop returns to duty 0 with direction lines LOW") {
    Rig rig;
    TB6612MotorDriver motors(rig.manager, rig.leftPwm, rig.rightPwm);
    motors.forward(0.7);
    motors.stop();
    checkSafeState(rig);
    CHECK(motors.status().left.direction == MotorDirection::Stopped);
    CHECK(motors.status().right.direction == MotorDirection::Stopped);
}

TEST_CASE("motor driver: zero speed means stopped, not forward at duty 0") {
    Rig rig;
    TB6612MotorDriver motors(rig.manager, rig.leftPwm, rig.rightPwm);
    motors.forward(0.5);
    motors.forward(0.0);
    checkSafeState(rig);
    CHECK(motors.status().left.direction == MotorDirection::Stopped);
}

// ── Speed handling ───────────────────────────────────────────────────────

TEST_CASE("motor driver: maximum speed gives full duty") {
    Rig rig;
    TB6612MotorDriver motors(rig.manager, rig.leftPwm, rig.rightPwm);
    motors.forward(1.0);
    CHECK(rig.leftPwm.dutyCycle() == 1.0);
    CHECK(rig.rightPwm.dutyCycle() == 1.0);
}

TEST_CASE("motor driver: speeds above the configured limit are clamped") {
    Rig rig;
    MotorConfig config;
    config.maxSpeed = 0.6;
    TB6612MotorDriver motors(rig.manager, rig.leftPwm, rig.rightPwm, config);

    motors.forward(1.0);
    CHECK(near(rig.leftPwm.dutyCycle(), 0.6));
    CHECK(near(rig.rightPwm.dutyCycle(), 0.6));

    motors.setTrackSpeeds(-0.9, 0.3);
    CHECK(near(motors.status().left.speed, -0.6));
    CHECK(near(rig.leftPwm.dutyCycle(), 0.6));
    CHECK(near(rig.rightPwm.dutyCycle(), 0.3));
}

TEST_CASE("motor driver: invalid speeds are rejected and the motors stop") {
    Rig rig;
    TB6612MotorDriver motors(rig.manager, rig.leftPwm, rig.rightPwm);

    for (const double bad : {kNaN, kInf, -kInf, -0.1, 1.5}) {
        motors.forward(0.5);
        CHECK_THROWS_AS(motors.forward(bad), InvalidSpeedError);
        checkSafeState(rig);
    }
    for (const double bad : {kNaN, 1.01, -1.01}) {
        motors.forward(0.5);
        CHECK_THROWS_AS(motors.setTrackSpeeds(bad, 0.2), InvalidSpeedError);
        checkSafeState(rig);
    }
    CHECK_THROWS_AS(motors.pivotLeft(kNaN), InvalidSpeedError);
    CHECK_THROWS_AS(motors.reverse(-0.5), InvalidSpeedError);   // reverse takes a magnitude
}

TEST_CASE("motor driver: both track speeds are validated before any output changes") {
    Rig rig;
    TB6612MotorDriver motors(rig.manager, rig.leftPwm, rig.rightPwm);
    CHECK_THROWS_AS(motors.setTrackSpeeds(0.5, kNaN), InvalidSpeedError);
    CHECK(!rig.leftPwm.wasEverNonZero());   // left never started
    checkSafeState(rig);
}

TEST_CASE("motor driver: left and right speeds are independent") {
    Rig rig;
    TB6612MotorDriver motors(rig.manager, rig.leftPwm, rig.rightPwm);
    motors.setTrackSpeeds(0.3, -0.8);
    checkLeftPins(rig, Level::High, Level::Low);
    checkRightPins(rig, Level::Low, Level::High);
    CHECK(near(rig.leftPwm.dutyCycle(), 0.3));
    CHECK(near(rig.rightPwm.dutyCycle(), 0.8));

    motors.setTrackSpeeds(0.0, 0.9);
    checkLeftPins(rig, Level::Low, Level::Low);
    CHECK(rig.leftPwm.dutyCycle() == 0.0);
    CHECK(near(rig.rightPwm.dutyCycle(), 0.9));
}

// ── Inversion and direction changes ──────────────────────────────────────

TEST_CASE("motor driver: direction inversion swaps IN1/IN2 per track") {
    Rig rig;
    MotorConfig config;
    config.invertLeft = true;
    TB6612MotorDriver motors(rig.manager, rig.leftPwm, rig.rightPwm, config);

    motors.forward(0.5);
    checkLeftPins(rig, Level::Low, Level::High);    // inverted
    checkRightPins(rig, Level::High, Level::Low);   // normal
    CHECK(motors.status().left.direction == MotorDirection::Forward);   // logical direction

    motors.reverse(0.5);
    checkLeftPins(rig, Level::High, Level::Low);
    checkRightPins(rig, Level::Low, Level::High);
}

TEST_CASE("motor driver: direction changes pass through zero duty, IN1/IN2 never both HIGH") {
    Rig rig;
    TB6612MotorDriver motors(rig.manager, rig.leftPwm, rig.rightPwm);
    motors.forward(0.5);
    motors.reverse(0.5);
    motors.pivotLeft(0.7);
    motors.setTrackSpeeds(0.2, -0.2);

    const auto& history = rig.leftPwm.dutyHistory();
    bool sawZeroBetween = false;
    for (std::size_t i = 1; i + 1 < history.size(); ++i) {
        if (history[i] == 0.0 && history[i - 1] > 0.0) {
            sawZeroBetween = true;
        }
    }
    CHECK(sawZeroBetween);
    checkInputsNeverBothHigh(rig.gpio);
}

// ── Emergency stop ───────────────────────────────────────────────────────

TEST_CASE("motor driver: emergency stop overrides every movement command") {
    Rig rig;
    TB6612MotorDriver motors(rig.manager, rig.leftPwm, rig.rightPwm);
    motors.forward(0.8);
    motors.emergencyStop();
    checkSafeState(rig);
    CHECK(motors.status().emergencyStopLatched);

    const std::size_t leftWrites = rig.leftPwm.dutyHistory().size();
    CHECK_THROWS_AS(motors.forward(0.5), EmergencyStopActiveError);
    CHECK_THROWS_AS(motors.reverse(0.5), EmergencyStopActiveError);
    CHECK_THROWS_AS(motors.turnLeft(0.5), EmergencyStopActiveError);
    CHECK_THROWS_AS(motors.turnRight(0.5), EmergencyStopActiveError);
    CHECK_THROWS_AS(motors.pivotLeft(0.5), EmergencyStopActiveError);
    CHECK_THROWS_AS(motors.pivotRight(0.5), EmergencyStopActiveError);
    CHECK_THROWS_AS(motors.setTrackSpeeds(0.5, 0.5), EmergencyStopActiveError);
    CHECK(rig.leftPwm.dutyHistory().size() == leftWrites);   // nothing reached the hardware
    checkSafeState(rig);

    CHECK_NOTHROW(motors.stop());   // stopping is always allowed
    CHECK(motors.status().emergencyStopLatched);
}

TEST_CASE("motor driver: clearing the emergency stop does not restart the motors") {
    Rig rig;
    TB6612MotorDriver motors(rig.manager, rig.leftPwm, rig.rightPwm);
    motors.forward(0.8);
    motors.emergencyStop();
    motors.clearEmergencyStop();
    CHECK(!motors.status().emergencyStopLatched);
    checkSafeState(rig);
    CHECK(motors.status().left.direction == MotorDirection::Stopped);
    CHECK_NOTHROW(motors.forward(0.3));   // a new, explicit command is needed
    CHECK(near(rig.leftPwm.dutyCycle(), 0.3));
}

TEST_CASE("motor driver: emergency stop still latches when an output fails") {
    Rig rig;
    TB6612MotorDriver motors(rig.manager, rig.leftPwm, rig.rightPwm);
    motors.forward(0.8);
    rig.leftPwm.failNextDutyWrites(1);
    motors.emergencyStop();   // noexcept: must not throw
    CHECK(motors.status().emergencyStopLatched);
    CHECK(rig.rightPwm.dutyCycle() == 0.0);
    checkLeftPins(rig, Level::Low, Level::Low);
    checkRightPins(rig, Level::Low, Level::Low);
}

TEST_CASE("motor driver: an output failure mid-command stops the motors") {
    Rig rig;
    TB6612MotorDriver motors(rig.manager, rig.leftPwm, rig.rightPwm);
    motors.forward(0.5);
    rig.rightPwm.failNextDutyWrites(1);
    CHECK_THROWS_AS(motors.reverse(0.5), MotorDriverError);
    checkSafeState(rig);
    CHECK(motors.status().left.direction == MotorDirection::Stopped);
}

// ── Shutdown and STBY ────────────────────────────────────────────────────

TEST_CASE("motor driver: shutdown zeroes PWM and lowers direction lines before GPIO release") {
    Rig rig;
    {
        TB6612MotorDriver motors(rig.manager, rig.leftPwm, rig.rightPwm);
        motors.setTrackSpeeds(0.6, -0.6);
        motors.shutdown();
        checkSafeState(rig);
        CHECK(!motors.status().active);
        CHECK(rig.gpio.claimedCount() == kPinMap.size());   // lines still owned at this point
        CHECK_THROWS_AS(motors.forward(0.5), MotorDriverError);
        CHECK_NOTHROW(motors.shutdown());   // idempotent
    }
    rig.manager.shutdown();
    CHECK(rig.gpio.claimedCount() == 0);
    checkSafeState(rig);
}

TEST_CASE("motor driver: destructor leaves the outputs safe (RAII)") {
    Rig rig;
    {
        TB6612MotorDriver motors(rig.manager, rig.leftPwm, rig.rightPwm);
        motors.pivotRight(0.9);
    }
    checkSafeState(rig);
    CHECK(rig.gpio.claimedCount() == kPinMap.size());
}

TEST_CASE("motor driver: STBY is never driven HIGH by any command") {
    Rig rig;
    {
        TB6612MotorDriver motors(rig.manager, rig.leftPwm, rig.rightPwm);
        motors.forward(1.0);
        motors.reverse(1.0);
        motors.turnLeft(0.5);
        motors.turnRight(0.5);
        motors.pivotLeft(0.5);
        motors.pivotRight(0.5);
        motors.setTrackSpeeds(-1.0, 1.0);
        motors.stop();
        motors.emergencyStop();
        motors.clearEmergencyStop();
        motors.forward(0.2);
        motors.shutdown();
    }
    rig.manager.shutdown();
    checkStbyNeverHigh(rig);
    for (const auto& event : rig.gpio.events()) {
        if (event.line == pinFor(PinRole::MotorStandby).bcm && event.op == Op::Write) {
            CHECK(event.level == Level::Low);
        }
    }
}

TEST_CASE("motor driver: GPIO still refuses STBY HIGH while a driver exists") {
    Rig rig;
    TB6612MotorDriver motors(rig.manager, rig.leftPwm, rig.rightPwm);
    motors.forward(0.5);
    CHECK_THROWS_AS(rig.manager.setOutput(PinRole::MotorStandby, Level::High), MotorPowerLockedError);
    checkStbyNeverHigh(rig);
}

#include "TestHarness.h"
#include "UltrasonicRig.h"

#include "payirbot/UltrasonicSensor.h"

#include <chrono>
#include <cmath>
#include <limits>
#include <string>

using namespace payirbot;
using namespace std::chrono_literals;
using testrig::bcm;
using testrig::UltrasonicRig;
using Op = MockGpioBackend::Op;

namespace {

constexpr double kTolCm = 0.05;  // 1 us poll resolution is about 0.017 cm

bool near(double a, double b, double tol = kTolCm) {
    return std::fabs(a - b) <= tol;
}

bool trigLowAndNeverStby(const UltrasonicRig& rig) {
    return rig.gpio.levelOf(bcm(PinRole::UltrasonicLeftTrig)) == Level::Low &&
           rig.gpio.levelOf(bcm(PinRole::UltrasonicRightTrig)) == Level::Low &&
           !rig.gpio.wasEverHigh(bcm(PinRole::MotorStandby));
}

UltrasonicMeasurement measureLeftAt(double cm) {
    UltrasonicRig rig;
    rig.left(EchoScenario::forDistance(cm));
    UltrasonicSensor sensor(rig.manager, rig.clock, leftUltrasonicConfig());
    return sensor.measure();
}

}  // namespace

TEST_CASE("ultrasonic: distance <-> echo duration conversion") {
    UltrasonicRig rig;
    UltrasonicSensor sensor(rig.manager, rig.clock, leftUltrasonicConfig());
    // 100 cm out and back at 343 m/s = 2 m / 343 m/s = 5830.9 us
    CHECK(sensor.echoDurationFor(100.0) == 5830903ns);
    CHECK(near(sensor.distanceForEcho(5830903ns), 100.0, 1e-4));
    CHECK(near(sensor.distanceForEcho(1ms), 17.15, 1e-9));
    CHECK(near(sensor.distanceForEcho(0ns), 0.0, 1e-12));
}

TEST_CASE("ultrasonic: measures valid distances across the range") {
    for (const double cm : {2.5, 10.0, 25.0, 100.0, 250.0, 399.0}) {
        const UltrasonicMeasurement m = measureLeftAt(cm);
        CHECK(m.status == UltrasonicStatus::Valid);
        CHECK(m.isValid());
        CHECK(m.distanceCm.has_value());
        CHECK(m.distanceCm && near(*m.distanceCm, cm));
        CHECK(m.rawDistanceCm && near(*m.rawDistanceCm, cm));
        CHECK(m.echoDelay >= 450us && m.echoDelay <= 451us);
    }
}

TEST_CASE("ultrasonic: below minimum and beyond maximum are not valid distances") {
    const UltrasonicMeasurement close = measureLeftAt(1.0);
    CHECK(close.status == UltrasonicStatus::TooClose);
    CHECK(!close.isValid());
    CHECK(!close.distanceCm.has_value());
    CHECK(close.rawDistanceCm && near(*close.rawDistanceCm, 1.0));

    const UltrasonicMeasurement far = measureLeftAt(420.0);
    CHECK(far.status == UltrasonicStatus::OutOfRange);
    CHECK(!far.distanceCm.has_value());
    CHECK(far.rawDistanceCm && near(*far.rawDistanceCm, 420.0));
}

TEST_CASE("ultrasonic: min/max boundaries are inclusive within poll resolution") {
    UltrasonicRig rig;
    UltrasonicConfig c = leftUltrasonicConfig();
    c.minDistanceCm = 10.0;
    c.maxDistanceCm = 200.0;
    UltrasonicSensor sensor(rig.manager, rig.clock, c);
    rig.left(EchoScenario::forDistance(10.05));
    CHECK(sensor.measure().status == UltrasonicStatus::Valid);
    rig.left(EchoScenario::forDistance(9.9));
    CHECK(sensor.measure().status == UltrasonicStatus::TooClose);
    rig.left(EchoScenario::forDistance(199.95));
    CHECK(sensor.measure().status == UltrasonicStatus::Valid);
    rig.left(EchoScenario::forDistance(200.1));
    CHECK(sensor.measure().status == UltrasonicStatus::OutOfRange);
}

TEST_CASE("ultrasonic: no echo times out after echoStartTimeout") {
    UltrasonicRig rig;
    rig.left(EchoScenario::noEcho());
    UltrasonicSensor sensor(rig.manager, rig.clock, leftUltrasonicConfig());
    const auto start = rig.clock.peekNow();
    const UltrasonicMeasurement m = sensor.measure();
    const auto elapsed = rig.clock.peekNow() - start;
    CHECK(m.status == UltrasonicStatus::NoEcho);
    CHECK(!m.distanceCm.has_value());
    CHECK(!m.rawDistanceCm.has_value());
    CHECK(elapsed >= 5000us && elapsed <= 5020us);  // 10 us trigger + 5 ms wait
    CHECK(m.detail.find("US_LEFT") != std::string::npos);
    CHECK(trigLowAndNeverStby(rig));
}

TEST_CASE("ultrasonic: echo that never falls times out after echoTimeout") {
    UltrasonicRig rig;
    rig.left(EchoScenario::echo(450us, 60ms));
    UltrasonicSensor sensor(rig.manager, rig.clock, leftUltrasonicConfig());
    const UltrasonicMeasurement m = sensor.measure();
    CHECK(m.status == UltrasonicStatus::EchoTimeout);
    CHECK(!m.distanceCm.has_value());
    CHECK(m.echoDuration >= 30ms && m.echoDuration <= 30001us);
    CHECK(trigLowAndNeverStby(rig));
}

TEST_CASE("ultrasonic: echo slower to start than echoStartTimeout is no echo") {
    UltrasonicRig rig;
    rig.left(EchoScenario::echo(6ms, 1ms));
    UltrasonicSensor sensor(rig.manager, rig.clock, leftUltrasonicConfig());
    CHECK(sensor.measure().status == UltrasonicStatus::NoEcho);
}

TEST_CASE("ultrasonic: ECHO stuck HIGH is reported without triggering") {
    UltrasonicRig rig;
    rig.left(EchoScenario::stuckHigh());
    UltrasonicSensor sensor(rig.manager, rig.clock, leftUltrasonicConfig());
    const UltrasonicMeasurement m = sensor.measure();
    CHECK(m.status == UltrasonicStatus::StuckHigh);
    CHECK(!m.distanceCm.has_value());
    CHECK(rig.echo.triggers().empty());
    CHECK(!rig.gpio.wasEverHigh(bcm(PinRole::UltrasonicLeftTrig)));
    CHECK(trigLowAndNeverStby(rig));
}

TEST_CASE("ultrasonic: ECHO read failure becomes GpioFailure, TRIG left LOW, no throw") {
    UltrasonicRig rig;
    rig.left(EchoScenario::forDistance(50.0));
    rig.gpio.failReadOf(bcm(PinRole::UltrasonicLeftEcho));
    UltrasonicSensor sensor(rig.manager, rig.clock, leftUltrasonicConfig());
    UltrasonicMeasurement m;
    CHECK_NOTHROW(m = sensor.measure());
    CHECK(m.status == UltrasonicStatus::GpioFailure);
    CHECK(!m.distanceCm.has_value());
    CHECK(m.detail.find("simulated failure reading") != std::string::npos);
    CHECK(trigLowAndNeverStby(rig));
}

TEST_CASE("ultrasonic: TRIG write failure becomes GpioFailure, no throw") {
    UltrasonicRig rig;
    rig.left(EchoScenario::forDistance(50.0));
    rig.gpio.failWriteOf(bcm(PinRole::UltrasonicLeftTrig));
    UltrasonicSensor sensor(rig.manager, rig.clock, leftUltrasonicConfig());
    UltrasonicMeasurement m;
    CHECK_NOTHROW(m = sensor.measure());
    CHECK(m.status == UltrasonicStatus::GpioFailure);
    CHECK(m.detail.find("could not drive TRIG LOW") != std::string::npos);
    CHECK(rig.gpio.levelOf(bcm(PinRole::UltrasonicLeftTrig)) == Level::Low);  // first write failed; never HIGH
    CHECK(!rig.gpio.wasEverHigh(bcm(PinRole::UltrasonicLeftTrig)));
}

TEST_CASE("ultrasonic: measuring after GPIO shutdown is a GpioFailure, not a throw") {
    UltrasonicRig rig;
    UltrasonicSensor sensor(rig.manager, rig.clock, leftUltrasonicConfig());
    rig.manager.shutdown();
    UltrasonicMeasurement m;
    CHECK_NOTHROW(m = sensor.measure());
    CHECK(m.status == UltrasonicStatus::GpioFailure);
}

TEST_CASE("ultrasonic: trigger pulse uses the configured width and ends LOW") {
    UltrasonicRig rig;
    rig.right(EchoScenario::forDistance(80.0));
    UltrasonicConfig c = rightUltrasonicConfig();
    c.triggerPulse = 15us;
    UltrasonicSensor sensor(rig.manager, rig.clock, c);
    CHECK(sensor.measure().isValid());
    CHECK(rig.echo.triggers().size() == 1);
    CHECK(rig.echo.triggers().size() > 0 && rig.echo.triggers()[0].trigLine == bcm(PinRole::UltrasonicRightTrig));
    CHECK(rig.echo.triggers().size() > 0 && rig.echo.triggers()[0].width == 15us);
    CHECK(rig.clock.sleeps().size() == 1);
    CHECK(rig.clock.sleeps().size() > 0 && rig.clock.sleeps()[0] == 15us);
    CHECK(rig.echo.triggerCount(bcm(PinRole::UltrasonicLeftTrig)) == 0);  // other sensor untouched
    CHECK(trigLowAndNeverStby(rig));
}

TEST_CASE("ultrasonic: only its own TRIG is written; reads only its own ECHO") {
    UltrasonicRig rig;
    rig.left(EchoScenario::forDistance(40.0));
    UltrasonicSensor sensor(rig.manager, rig.clock, leftUltrasonicConfig());
    const std::size_t before = rig.gpio.events().size();
    CHECK(sensor.measure().isValid());
    const auto& events = rig.gpio.events();
    for (std::size_t i = before; i < events.size(); ++i) {
        if (events[i].op == Op::Write) {
            CHECK(events[i].line == bcm(PinRole::UltrasonicLeftTrig));
        }
        if (events[i].op == Op::Read) {
            CHECK(events[i].line == bcm(PinRole::UltrasonicLeftEcho));
        }
    }
}

TEST_CASE("ultrasonic: poll interval sleeps between reads and keeps resolution") {
    UltrasonicRig rig;
    rig.left(EchoScenario::forDistance(100.0));
    UltrasonicConfig c = leftUltrasonicConfig();
    c.pollInterval = 20us;
    UltrasonicSensor sensor(rig.manager, rig.clock, c);
    const UltrasonicMeasurement m = sensor.measure();
    CHECK(m.isValid());
    CHECK(m.distanceCm && near(*m.distanceCm, 100.0, 0.5));  // 21 us steps ~ 0.36 cm
    CHECK(rig.clock.sleeps().size() > 10);
}

TEST_CASE("ultrasonic: speed of sound setting scales the distance") {
    UltrasonicRig rig;
    rig.left(EchoScenario::forDistance(100.0, 343.0));
    UltrasonicConfig c = leftUltrasonicConfig();
    c.speedOfSoundMps = 331.3;  // 0 C
    UltrasonicSensor sensor(rig.manager, rig.clock, c);
    const UltrasonicMeasurement m = sensor.measure();
    CHECK(m.distanceCm && near(*m.distanceCm, 100.0 * 331.3 / 343.0));
}

TEST_CASE("ultrasonic: identical scenarios give identical measurements (deterministic)") {
    UltrasonicRig a;
    UltrasonicRig b;
    a.left(EchoScenario::forDistance(123.4));
    b.left(EchoScenario::forDistance(123.4));
    UltrasonicSensor sa(a.manager, a.clock, leftUltrasonicConfig());
    UltrasonicSensor sb(b.manager, b.clock, leftUltrasonicConfig());
    for (int i = 0; i < 3; ++i) {
        const UltrasonicMeasurement ma = sa.measure();
        const UltrasonicMeasurement mb = sb.measure();
        CHECK(ma.status == mb.status);
        CHECK(ma.echoDuration == mb.echoDuration);
        CHECK(ma.echoDelay == mb.echoDelay);
        CHECK(ma.distanceCm == mb.distanceCm);
        a.clock.advance(60ms);
        b.clock.advance(60ms);
    }
    CHECK(a.clock.peekNow() == b.clock.peekNow());
    CHECK(a.gpio.events().size() == b.gpio.events().size());
}

TEST_CASE("ultrasonic: configuration validation") {
    UltrasonicRig rig;
    auto expectInvalid = [&](UltrasonicConfig c) {
        CHECK_THROWS_AS(validateUltrasonicConfig(c), UltrasonicConfigError);
        CHECK_THROWS_AS(UltrasonicSensor(rig.manager, rig.clock, c), UltrasonicConfigError);
    };
    CHECK_NOTHROW(validateUltrasonicConfig(leftUltrasonicConfig()));
    CHECK_NOTHROW(validateUltrasonicConfig(rightUltrasonicConfig()));

    UltrasonicConfig c = leftUltrasonicConfig();
    c.trig = PinRole::MotorStandby;  // must never be usable as a trigger
    expectInvalid(c);
    c = leftUltrasonicConfig();
    c.trig = PinRole::UltrasonicLeftEcho;
    expectInvalid(c);
    c = leftUltrasonicConfig();
    c.echo = PinRole::IrS1;
    expectInvalid(c);
    c = leftUltrasonicConfig();
    c.echo = PinRole::UltrasonicRightEcho;  // mixed sensors
    expectInvalid(c);

    c = leftUltrasonicConfig();
    c.triggerPulse = 9us;
    expectInvalid(c);
    c = leftUltrasonicConfig();
    c.triggerPulse = 1001us;
    expectInvalid(c);

    for (const double speed : {0.0, -343.0, 299.0, 381.0, std::numeric_limits<double>::quiet_NaN(),
                               std::numeric_limits<double>::infinity()}) {
        c = leftUltrasonicConfig();
        c.speedOfSoundMps = speed;
        expectInvalid(c);
    }

    c = leftUltrasonicConfig();
    c.minDistanceCm = 0.0;
    expectInvalid(c);
    c = leftUltrasonicConfig();
    c.minDistanceCm = 50.0;
    c.maxDistanceCm = 50.0;
    expectInvalid(c);
    c = leftUltrasonicConfig();
    c.maxDistanceCm = std::numeric_limits<double>::infinity();
    expectInvalid(c);

    c = leftUltrasonicConfig();
    c.echoTimeout = 20ms;  // 400 cm needs about 23.3 ms
    expectInvalid(c);
    c = leftUltrasonicConfig();
    c.echoTimeout = 101ms;
    expectInvalid(c);
    c = leftUltrasonicConfig();
    c.echoStartTimeout = 0us;
    expectInvalid(c);
    c = leftUltrasonicConfig();
    c.pollInterval = 5ms;  // not shorter than echoStartTimeout
    expectInvalid(c);
    c = leftUltrasonicConfig();
    c.pollInterval = -1us;
    expectInvalid(c);

    c = leftUltrasonicConfig();
    c.maxDistanceCm = 300.0;
    c.echoTimeout = 18ms;  // 300 cm needs about 17.5 ms: allowed
    CHECK_NOTHROW(validateUltrasonicConfig(c));
}

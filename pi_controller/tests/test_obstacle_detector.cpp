#include "TestHarness.h"
#include "UltrasonicRig.h"

#include "payirbot/ObstacleDetector.h"
#include "payirbot/UltrasonicSensor.h"

#include <chrono>
#include <cmath>
#include <limits>

using namespace payirbot;
using namespace std::chrono_literals;
using testrig::bcm;
using testrig::UltrasonicRig;
using Op = MockGpioBackend::Op;

namespace {

struct DetectorRig : UltrasonicRig {
    UltrasonicSensor leftSensor{manager, clock, leftUltrasonicConfig()};
    UltrasonicSensor rightSensor{manager, clock, rightUltrasonicConfig()};
    ObstacleDetector detector{leftSensor, rightSensor, clock, ObstacleConfig{}};

    ObstacleReport scanAt(double leftCm, double rightCm) {
        left(EchoScenario::forDistance(leftCm));
        right(EchoScenario::forDistance(rightCm));
        return detector.scan();
    }
};

UltrasonicMeasurement validAt(double cm) {
    UltrasonicMeasurement m;
    m.status = UltrasonicStatus::Valid;
    m.distanceCm = cm;
    m.rawDistanceCm = cm;
    return m;
}

UltrasonicMeasurement withStatus(UltrasonicStatus status) {
    UltrasonicMeasurement m;
    m.status = status;
    return m;
}

bool near(double a, double b) {
    return std::fabs(a - b) <= 0.05;
}

}  // namespace

TEST_CASE("obstacle: both sides clear -> area clear") {
    DetectorRig rig;
    const ObstacleReport r = rig.scanAt(100.0, 150.0);
    CHECK(r.left.state == SideState::Clear);
    CHECK(r.right.state == SideState::Clear);
    CHECK(r.overall == AreaState::Clear);
    CHECK(r.pathClear());
    CHECK(!r.obstacleDetected());
}

TEST_CASE("obstacle: left obstacle only, identities preserved") {
    DetectorRig rig;
    const ObstacleReport r = rig.scanAt(12.0, 150.0);
    CHECK(r.left.state == SideState::Obstacle);
    CHECK(r.right.state == SideState::Clear);
    CHECK(r.overall == AreaState::Obstacle);
    CHECK(!r.pathClear());
    CHECK(r.obstacleDetected());
    CHECK(r.left.measurement.distanceCm && near(*r.left.measurement.distanceCm, 12.0));
    CHECK(r.right.measurement.distanceCm && near(*r.right.measurement.distanceCm, 150.0));
    CHECK(r.left.measurement.detail.find("US_LEFT") != std::string::npos);
    CHECK(r.right.measurement.detail.find("US_RIGHT") != std::string::npos);
}

TEST_CASE("obstacle: right obstacle only") {
    DetectorRig rig;
    const ObstacleReport r = rig.scanAt(150.0, 8.0);
    CHECK(r.left.state == SideState::Clear);
    CHECK(r.right.state == SideState::Obstacle);
    CHECK(r.overall == AreaState::Obstacle);
    CHECK(!r.pathClear());
    CHECK(r.right.measurement.distanceCm && near(*r.right.measurement.distanceCm, 8.0));
}

TEST_CASE("obstacle: both sides blocked") {
    DetectorRig rig;
    const ObstacleReport r = rig.scanAt(20.0, 15.0);
    CHECK(r.left.state == SideState::Obstacle);
    CHECK(r.right.state == SideState::Obstacle);
    CHECK(r.overall == AreaState::Obstacle);
    CHECK(!r.pathClear());
}

TEST_CASE("obstacle: threshold boundary (distance <= threshold is an obstacle)") {
    CHECK(classify(validAt(25.0), 25.0) == SideState::Obstacle);
    CHECK(classify(validAt(24.999), 25.0) == SideState::Obstacle);
    CHECK(classify(validAt(25.001), 25.0) == SideState::Clear);

    DetectorRig rig;
    CHECK(rig.scanAt(24.9, 25.1).left.state == SideState::Obstacle);
    CHECK(rig.scanAt(24.9, 25.1).right.state == SideState::Clear);
}

TEST_CASE("obstacle: invalid left reading is never clear") {
    DetectorRig rig;
    rig.left(EchoScenario::noEcho());
    rig.right(EchoScenario::forDistance(150.0));
    const ObstacleReport r = rig.detector.scan();
    CHECK(r.left.state == SideState::Fault);
    CHECK(r.right.state == SideState::Clear);
    CHECK(r.overall == AreaState::Fault);
    CHECK(!r.pathClear());
}

TEST_CASE("obstacle: invalid right reading is never clear") {
    DetectorRig rig;
    rig.left(EchoScenario::forDistance(150.0));
    rig.right(EchoScenario::echo(450us, 60ms));  // echo never falls -> EchoTimeout
    const ObstacleReport r = rig.detector.scan();
    CHECK(r.left.state == SideState::Clear);
    CHECK(r.right.state == SideState::Unknown);
    CHECK(r.right.measurement.status == UltrasonicStatus::EchoTimeout);
    CHECK(r.overall == AreaState::Unknown);
    CHECK(!r.pathClear());
}

TEST_CASE("obstacle: every non-valid status maps to Fault or Unknown, never Clear") {
    CHECK(classify(withStatus(UltrasonicStatus::NoEcho), 25.0) == SideState::Fault);
    CHECK(classify(withStatus(UltrasonicStatus::StuckHigh), 25.0) == SideState::Fault);
    CHECK(classify(withStatus(UltrasonicStatus::GpioFailure), 25.0) == SideState::Fault);
    CHECK(classify(withStatus(UltrasonicStatus::TooClose), 25.0) == SideState::Unknown);
    CHECK(classify(withStatus(UltrasonicStatus::OutOfRange), 25.0) == SideState::Unknown);
    CHECK(classify(withStatus(UltrasonicStatus::EchoTimeout), 25.0) == SideState::Unknown);
    CHECK(classify(withStatus(UltrasonicStatus::Valid), 25.0) == SideState::Unknown);  // Valid without a distance
}

TEST_CASE("obstacle: out-of-range and too-close readings are unknown, not clear") {
    DetectorRig rig;
    CHECK(rig.scanAt(450.0, 100.0).left.state == SideState::Unknown);
    CHECK(!rig.scanAt(450.0, 100.0).pathClear());
    CHECK(rig.scanAt(100.0, 1.0).right.state == SideState::Unknown);
}

TEST_CASE("obstacle: fault outranks obstacle in the overall state") {
    DetectorRig rig;
    rig.left(EchoScenario::forDistance(10.0));
    rig.right(EchoScenario::stuckHigh());
    const ObstacleReport r = rig.detector.scan();
    CHECK(r.left.state == SideState::Obstacle);
    CHECK(r.right.state == SideState::Fault);
    CHECK(r.overall == AreaState::Fault);
    CHECK(r.obstacleDetected());
}

TEST_CASE("obstacle: GPIO failure on one sensor is a fault on that side only") {
    DetectorRig rig;
    rig.gpio.failReadOf(bcm(PinRole::UltrasonicRightEcho));
    ObstacleReport r;
    CHECK_NOTHROW(r = rig.scanAt(100.0, 100.0));
    CHECK(r.left.state == SideState::Clear);
    CHECK(r.right.state == SideState::Fault);
    CHECK(r.right.measurement.status == UltrasonicStatus::GpioFailure);
    CHECK(!r.pathClear());
}

TEST_CASE("obstacle: sensors are triggered sequentially, left then right, spaced") {
    DetectorRig rig;
    for (int i = 0; i < 3; ++i) {
        rig.scanAt(300.0, 300.0);  // longest echoes in the test range
    }
    const auto& t = rig.echo.triggers();
    CHECK(t.size() == 6);
    for (std::size_t i = 0; i < t.size(); ++i) {
        const PinRole expected = (i % 2 == 0) ? PinRole::UltrasonicLeftTrig : PinRole::UltrasonicRightTrig;
        CHECK(t[i].trigLine == bcm(expected));
    }
    const auto echoWidth = EchoScenario::forDistance(300.0).width;
    for (std::size_t i = 1; i < t.size(); ++i) {
        // previous ping's echo had ended, plus at least the quiet period
        const auto previousEchoEnd = t[i - 1].start + t[i - 1].width + 450us + echoWidth;
        CHECK(t[i].start >= previousEchoEnd + 60ms);
    }
    CHECK(rig.echo.overlapCount() == 0);
}

TEST_CASE("obstacle: the quiet period also applies when a sensor faults") {
    DetectorRig rig;
    rig.left(EchoScenario::noEcho());
    rig.right(EchoScenario::forDistance(100.0));
    rig.detector.scan();
    rig.detector.scan();
    const auto& t = rig.echo.triggers();
    CHECK(t.size() == 4);
    for (std::size_t i = 1; i < t.size(); ++i) {
        CHECK(t[i].start - t[i - 1].start >= 60ms);
    }
    CHECK(rig.echo.overlapCount() == 0);
}

TEST_CASE("obstacle: no wait when enough time has already passed") {
    DetectorRig rig;
    rig.scanAt(100.0, 100.0);
    const std::size_t sleepsBefore = rig.clock.sleeps().size();
    rig.clock.advance(1s);
    rig.scanAt(100.0, 100.0);
    // left needed no quiet-period sleep; only trigger pulses + the right gap
    std::size_t gapSleeps = 0;
    for (std::size_t i = sleepsBefore; i < rig.clock.sleeps().size(); ++i) {
        gapSleeps += rig.clock.sleeps()[i] > 1ms ? 1u : 0u;
    }
    CHECK(gapSleeps == 1);
}

TEST_CASE("obstacle: scans only touch the ultrasonic lines; motors and STBY untouched") {
    DetectorRig rig;
    const std::size_t before = rig.gpio.events().size();
    rig.scanAt(10.0, 10.0);
    rig.scanAt(200.0, 200.0);
    const auto& events = rig.gpio.events();
    for (std::size_t i = before; i < events.size(); ++i) {
        if (events[i].op == Op::Write) {
            CHECK(events[i].line == bcm(PinRole::UltrasonicLeftTrig) ||
                  events[i].line == bcm(PinRole::UltrasonicRightTrig));
        }
    }
    CHECK(!rig.gpio.wasEverHigh(bcm(PinRole::MotorStandby)));
    for (const PinRole motor : {PinRole::MotorPwmA, PinRole::MotorAIn1, PinRole::MotorAIn2, PinRole::MotorPwmB,
                                PinRole::MotorBIn1, PinRole::MotorBIn2}) {
        CHECK(!rig.gpio.wasEverHigh(bcm(motor)));
    }
}

TEST_CASE("obstacle: sequence number increments every scan") {
    DetectorRig rig;
    CHECK(rig.scanAt(100.0, 100.0).sequence == 1);
    CHECK(rig.scanAt(100.0, 100.0).sequence == 2);
    CHECK(rig.scanAt(10.0, 100.0).sequence == 3);
}

TEST_CASE("obstacle: identical scenarios give identical reports (deterministic)") {
    DetectorRig a;
    DetectorRig b;
    for (const double cm : {10.0, 30.0, 77.7}) {
        const ObstacleReport ra = a.scanAt(cm, cm + 5.0);
        const ObstacleReport rb = b.scanAt(cm, cm + 5.0);
        CHECK(ra.overall == rb.overall);
        CHECK(ra.left.measurement.echoDuration == rb.left.measurement.echoDuration);
        CHECK(ra.right.measurement.echoDuration == rb.right.measurement.echoDuration);
    }
    CHECK(a.clock.peekNow() == b.clock.peekNow());
}

TEST_CASE("obstacle: configuration validation") {
    UltrasonicRig rig;
    UltrasonicSensor left(rig.manager, rig.clock, leftUltrasonicConfig());
    UltrasonicSensor right(rig.manager, rig.clock, rightUltrasonicConfig());
    auto expectInvalid = [&](ObstacleConfig c) {
        CHECK_THROWS_AS(ObstacleDetector(left, right, rig.clock, c), ObstacleConfigError);
    };
    CHECK_NOTHROW(ObstacleDetector(left, right, rig.clock, ObstacleConfig{}));

    ObstacleConfig c;
    c.thresholdCm = 2.0;  // equal to the sensor minimum: could never be measured reliably
    expectInvalid(c);
    c.thresholdCm = 400.0;
    expectInvalid(c);
    c.thresholdCm = std::numeric_limits<double>::quiet_NaN();
    expectInvalid(c);
    c.thresholdCm = -5.0;
    expectInvalid(c);
    c = ObstacleConfig{};
    c.interSensorDelay = 0ms;
    expectInvalid(c);
    c.interSensorDelay = 1001ms;
    expectInvalid(c);

    // left/right swapped, or the same sensor twice
    CHECK_THROWS_AS(ObstacleDetector(right, left, rig.clock, ObstacleConfig{}), ObstacleConfigError);
    CHECK_THROWS_AS(ObstacleDetector(left, left, rig.clock, ObstacleConfig{}), ObstacleConfigError);
}

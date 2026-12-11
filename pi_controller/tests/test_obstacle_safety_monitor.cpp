#include "TestHarness.h"
#include "UltrasonicRig.h"

#include "payirbot/MockPwmChannel.h"
#include "payirbot/ObstacleDetector.h"
#include "payirbot/ObstacleSafetyMonitor.h"
#include "payirbot/TB6612MotorDriver.h"
#include "payirbot/UltrasonicSensor.h"

#include <limits>
#include <optional>
#include <string>
#include <vector>

using namespace payirbot;
using testrig::bcm;
using E = SafetyEventType;
using S = SafetyState;

namespace {

SideReport makeSide(SideState state, UltrasonicStatus status, std::optional<double> cm) {
    SideReport s;
    s.state = state;
    s.measurement.status = status;
    s.measurement.distanceCm = (status == UltrasonicStatus::Valid) ? cm : std::nullopt;
    s.measurement.rawDistanceCm = cm;
    s.measurement.detail = "test";
    return s;
}

SideReport clearSide(double cm = 100.0) { return makeSide(SideState::Clear, UltrasonicStatus::Valid, cm); }
SideReport obstacleSide(double cm = 10.0) { return makeSide(SideState::Obstacle, UltrasonicStatus::Valid, cm); }
SideReport faultSide(UltrasonicStatus status = UltrasonicStatus::NoEcho) {
    return makeSide(SideState::Fault, status, std::nullopt);
}
SideReport unknownSide(UltrasonicStatus status = UltrasonicStatus::EchoTimeout) {
    return makeSide(SideState::Unknown, status, std::nullopt);
}

std::vector<E> types(const std::vector<SafetyEvent>& events) {
    std::vector<E> out;
    for (const SafetyEvent& e : events) {
        out.push_back(e.type);
    }
    return out;
}

struct Feed {
    ObstacleSafetyMonitor monitor;
    std::uint64_t sequence = 0;
    std::vector<SafetyEvent> all;

    explicit Feed(SafetyMonitorConfig config = {}) : monitor(config) {}

    std::vector<SafetyEvent> scan(const SideReport& left, const SideReport& right) {
        ObstacleReport r;
        r.sequence = ++sequence;
        r.left = left;
        r.right = right;
        const std::vector<SafetyEvent> events = monitor.onScan(r);
        all.insert(all.end(), events.begin(), events.end());
        return events;
    }
    std::vector<SafetyEvent> clear() { return scan(clearSide(), clearSide()); }
    void clearTimes(int n) {
        for (int i = 0; i < n; ++i) {
            clear();
        }
    }
    std::size_t count(E type) const {
        std::size_t n = 0;
        for (const SafetyEvent& e : all) {
            n += e.type == type ? 1u : 0u;
        }
        return n;
    }
};

}  // namespace

// ── startup and the three-scan rule ─────────────────────────────────────

TEST_CASE("safety: starts locked with no permission and no events") {
    ObstacleSafetyMonitor m;
    CHECK(m.getSafetyState() == S::Locked);
    CHECK(!m.isMovementPermitted());
    CHECK(m.getConsecutiveClearCount() == 0);
    CHECK(!m.obstacleLatched());
    CHECK(!m.faultLatched());
    CHECK(!m.lastAssessment().has_value());
}

TEST_CASE("safety: one and two clear scans do not unlock; the third does") {
    Feed f;
    CHECK(f.clear().empty());
    CHECK(!f.monitor.isMovementPermitted());
    CHECK(f.monitor.getConsecutiveClearCount() == 1);
    CHECK(f.clear().empty());
    CHECK(!f.monitor.isMovementPermitted());
    CHECK(f.monitor.getConsecutiveClearCount() == 2);
    CHECK(f.monitor.getSafetyState() == S::Locked);

    const auto events = f.clear();
    CHECK(f.monitor.isMovementPermitted());
    CHECK(f.monitor.getSafetyState() == S::Clear);
    CHECK(f.monitor.getConsecutiveClearCount() == 3);
    // startup lock had no obstacle or fault: only the release event
    CHECK(types(events) == std::vector<E>{E::SafetyReleased});
    CHECK(events.size() > 0 && events[0].scanSequence == 3);
    CHECK(events.size() > 0 && events[0].stateAfter == S::Clear);
}

TEST_CASE("safety: further clear scans keep CLEAR and emit nothing") {
    Feed f;
    f.clearTimes(3);
    for (int i = 0; i < 100; ++i) {
        CHECK(f.clear().empty());
    }
    CHECK(f.monitor.isMovementPermitted());
    CHECK(f.monitor.getConsecutiveClearCount() >= 3);
    CHECK(f.count(E::SafetyReleased) == 1);
}

TEST_CASE("safety: required clear scans is configurable") {
    SafetyMonitorConfig c;
    c.requiredClearScans = 5;
    Feed f(c);
    f.clearTimes(4);
    CHECK(!f.monitor.isMovementPermitted());
    f.clear();
    CHECK(f.monitor.isMovementPermitted());
}

// ── obstacles ───────────────────────────────────────────────────────────

TEST_CASE("safety: obstacle on the left locks immediately from CLEAR") {
    Feed f;
    f.clearTimes(3);
    const auto events = f.scan(obstacleSide(12.0), clearSide());
    CHECK(!f.monitor.isMovementPermitted());
    CHECK(f.monitor.getSafetyState() == S::ObstacleDetected);
    CHECK(f.monitor.getConsecutiveClearCount() == 0);
    CHECK(types(events) == (std::vector<E>{E::SafetyLocked, E::ObstacleDetected}));
    CHECK(events.size() > 1 && events[1].scan.has_value());
    CHECK(events.size() > 1 && events[1].scan && events[1].scan->left.state == SideState::Obstacle);
    CHECK(events.size() > 1 && events[1].detail.find("left obstacle at 12.0 cm") != std::string::npos);
    CHECK(events.size() > 1 && events[1].assessment == ScanAssessment::Obstacle);
}

TEST_CASE("safety: obstacle on the right locks immediately from CLEAR") {
    Feed f;
    f.clearTimes(3);
    const auto events = f.scan(clearSide(), obstacleSide(5.0));
    CHECK(!f.monitor.isMovementPermitted());
    CHECK(f.monitor.getSafetyState() == S::ObstacleDetected);
    CHECK(types(events) == (std::vector<E>{E::SafetyLocked, E::ObstacleDetected}));
    CHECK(events.size() > 1 && events[1].detail.find("right obstacle at 5.0 cm") != std::string::npos);
}

TEST_CASE("safety: obstacle during startup enters OBSTACLE_DETECTED without SAFETY_LOCKED") {
    Feed f;
    const auto events = f.scan(obstacleSide(), clearSide());
    CHECK(f.monitor.getSafetyState() == S::ObstacleDetected);
    CHECK(types(events) == std::vector<E>{E::ObstacleDetected});  // was never released
}

TEST_CASE("safety: obstacle resets the clear counter") {
    Feed f;
    f.clearTimes(2);
    CHECK(f.monitor.getConsecutiveClearCount() == 2);
    f.scan(obstacleSide(), clearSide());
    CHECK(f.monitor.getConsecutiveClearCount() == 0);
    f.clearTimes(2);
    CHECK(!f.monitor.isMovementPermitted());  // 2 + 2 is not 3 consecutive
    f.clear();
    CHECK(f.monitor.isMovementPermitted());
}

TEST_CASE("safety: obstacle event is not repeated while the obstacle stays") {
    Feed f;
    f.clearTimes(3);
    f.scan(obstacleSide(10.0), clearSide());
    for (int i = 0; i < 20; ++i) {
        CHECK(f.scan(obstacleSide(10.0 + i * 0.1), clearSide()).empty());
        CHECK(f.scan(clearSide(), obstacleSide()).empty());  // moving to the other side: same lock
    }
    CHECK(f.count(E::ObstacleDetected) == 1);
    CHECK(f.count(E::SafetyLocked) == 1);
}

TEST_CASE("safety: obstacle cleared is emitted once after three clear scans") {
    Feed f;
    f.clearTimes(3);
    f.scan(obstacleSide(), obstacleSide());
    CHECK(f.clear().empty());
    CHECK(f.clear().empty());
    const auto events = f.clear();
    CHECK(types(events) == (std::vector<E>{E::ObstacleCleared, E::SafetyReleased}));
    CHECK(f.monitor.isMovementPermitted());
    CHECK(!f.monitor.obstacleLatched());
    f.clearTimes(10);
    CHECK(f.count(E::ObstacleCleared) == 1);
}

TEST_CASE("safety: a second obstacle after recovery produces a new event pair") {
    Feed f;
    f.clearTimes(3);
    f.scan(obstacleSide(), clearSide());
    f.clearTimes(3);
    f.scan(clearSide(), obstacleSide());
    f.clearTimes(3);
    CHECK(f.count(E::ObstacleDetected) == 2);
    CHECK(f.count(E::ObstacleCleared) == 2);
    CHECK(f.count(E::SafetyLocked) == 2);
    CHECK(f.count(E::SafetyReleased) == 3);
}

TEST_CASE("safety: threshold boundary: exactly at the threshold is an obstacle, just above is clear") {
    Feed f;
    // detector-independent check: even if a side claims Clear, <= threshold is an obstacle
    f.scan(makeSide(SideState::Clear, UltrasonicStatus::Valid, 25.0), clearSide());
    CHECK(f.monitor.getSafetyState() == S::ObstacleDetected);
    CHECK(f.monitor.lastAssessment() == ScanAssessment::Obstacle);

    Feed g;
    for (int i = 0; i < 3; ++i) {
        g.scan(clearSide(25.001), clearSide(25.001));
    }
    CHECK(g.monitor.isMovementPermitted());
}

TEST_CASE("safety: both sides must be clear") {
    Feed f;
    for (int i = 0; i < 10; ++i) {
        f.scan(clearSide(), unknownSide());
        f.scan(unknownSide(), clearSide());
    }
    CHECK(!f.monitor.isMovementPermitted());
    CHECK(f.monitor.getConsecutiveClearCount() == 0);
    CHECK(f.count(E::SafetyReleased) == 0);
}

// ── unknown / invalid readings ──────────────────────────────────────────

TEST_CASE("safety: every unknown status resets the counter and never counts as clear") {
    for (const UltrasonicStatus status :
         {UltrasonicStatus::TooClose, UltrasonicStatus::OutOfRange, UltrasonicStatus::EchoTimeout}) {
        Feed f;
        f.clearTimes(2);
        const auto events = f.scan(clearSide(), unknownSide(status));
        CHECK(events.empty());
        CHECK(f.monitor.getConsecutiveClearCount() == 0);
        CHECK(f.monitor.getSafetyState() == S::Locked);
        CHECK(f.monitor.lastAssessment() == ScanAssessment::Unknown);
        f.clearTimes(2);
        CHECK(!f.monitor.isMovementPermitted());
    }
}

TEST_CASE("safety: Valid status without a usable distance is unknown, not clear") {
    Feed f;
    for (int i = 0; i < 5; ++i) {
        f.scan(makeSide(SideState::Clear, UltrasonicStatus::Valid, std::nullopt), clearSide());
        f.scan(makeSide(SideState::Clear, UltrasonicStatus::Valid, std::numeric_limits<double>::quiet_NaN()),
               clearSide());
        f.scan(makeSide(SideState::Clear, UltrasonicStatus::EchoTimeout, 300.0), clearSide());  // not Valid
    }
    CHECK(!f.monitor.isMovementPermitted());
    CHECK(f.monitor.getConsecutiveClearCount() == 0);
}

TEST_CASE("safety: unknown reading in CLEAR revokes permission with SAFETY_LOCKED only") {
    Feed f;
    f.clearTimes(3);
    const auto events = f.scan(unknownSide(), clearSide());
    CHECK(!f.monitor.isMovementPermitted());
    CHECK(f.monitor.getSafetyState() == S::Locked);
    CHECK(types(events) == std::vector<E>{E::SafetyLocked});
    f.clearTimes(3);
    CHECK(f.monitor.isMovementPermitted());
    CHECK(f.count(E::ObstacleCleared) == 0);  // nothing to clear: it was not an obstacle
}

TEST_CASE("safety: unknown reading while an obstacle is latched keeps OBSTACLE_DETECTED") {
    Feed f;
    f.scan(obstacleSide(), clearSide());
    f.scan(unknownSide(), unknownSide());
    CHECK(f.monitor.getSafetyState() == S::ObstacleDetected);
    f.clearTimes(3);
    CHECK(f.count(E::ObstacleCleared) == 1);
}

TEST_CASE("safety: alternating clear and obstacle scans never unlock") {
    Feed f;
    for (int i = 0; i < 50; ++i) {
        f.clear();
        f.scan(i % 2 ? obstacleSide() : clearSide(), i % 2 ? clearSide() : obstacleSide());
        CHECK(!f.monitor.isMovementPermitted());
    }
    CHECK(f.count(E::SafetyReleased) == 0);
    CHECK(f.count(E::ObstacleDetected) == 1);  // latched once, never cleared
}

TEST_CASE("safety: two clear, one invalid, repeated, never unlocks") {
    Feed f;
    for (int i = 0; i < 50; ++i) {
        f.clearTimes(2);
        f.scan(clearSide(), (i % 2) ? unknownSide() : faultSide());
        CHECK(!f.monitor.isMovementPermitted());
    }
    CHECK(f.count(E::SafetyReleased) == 0);
}

TEST_CASE("safety: alternating valid and invalid scans never unlock") {
    Feed f;
    for (int i = 0; i < 50; ++i) {
        f.clear();
        f.scan(unknownSide(), clearSide());
        CHECK(!f.monitor.isMovementPermitted());
    }
    CHECK(f.count(E::SafetyReleased) == 0);
}

// ── sensor faults ───────────────────────────────────────────────────────

TEST_CASE("safety: every fault status prevents movement and is distinguishable from an obstacle") {
    for (const UltrasonicStatus status :
         {UltrasonicStatus::NoEcho, UltrasonicStatus::StuckHigh, UltrasonicStatus::GpioFailure}) {
        Feed f;
        f.clearTimes(3);
        const auto events = f.scan(clearSide(), faultSide(status));
        CHECK(!f.monitor.isMovementPermitted());
        CHECK(f.monitor.getSafetyState() == S::SensorFault);
        CHECK(f.monitor.faultLatched());
        CHECK(!f.monitor.obstacleLatched());
        CHECK(types(events) == (std::vector<E>{E::SafetyLocked, E::SensorFault}));
        CHECK(events.size() > 1 && events[1].assessment == ScanAssessment::Fault);
        CHECK(events.size() > 1 && events[1].detail.find("right sensor fault") != std::string::npos);
        CHECK(events.size() > 1 && events[1].detail.find(toString(status)) != std::string::npos);
    }
}

TEST_CASE("safety: one good scan after a fault does not recover it") {
    Feed f;
    f.scan(faultSide(), clearSide());
    f.clear();
    CHECK(f.monitor.getSafetyState() == S::SensorFault);
    CHECK(!f.monitor.isMovementPermitted());
    f.clear();
    CHECK(f.monitor.getSafetyState() == S::SensorFault);
}

TEST_CASE("safety: fault recovery needs three consecutive valid clear scans and emits SENSOR_RECOVERED once") {
    Feed f;
    f.clearTimes(3);
    f.scan(faultSide(), clearSide());
    f.clearTimes(2);
    f.scan(clearSide(), unknownSide());  // interrupts the recovery
    f.clearTimes(2);
    CHECK(f.monitor.getSafetyState() == S::SensorFault);
    const auto events = f.clear();
    CHECK(types(events) == (std::vector<E>{E::SensorRecovered, E::SafetyReleased}));
    CHECK(f.monitor.isMovementPermitted());
    CHECK(!f.monitor.faultLatched());
    f.clearTimes(5);
    CHECK(f.count(E::SensorRecovered) == 1);
    CHECK(f.count(E::SensorFault) == 1);
}

TEST_CASE("safety: repeated faults emit SENSOR_FAULT once") {
    Feed f;
    for (int i = 0; i < 10; ++i) {
        f.scan(faultSide(), faultSide(UltrasonicStatus::StuckHigh));
        f.scan(clearSide(), clearSide());
    }
    CHECK(f.count(E::SensorFault) == 1);
    CHECK(f.monitor.getSafetyState() == S::SensorFault);
}

TEST_CASE("safety: fault outranks obstacle, both are reported, both recover together") {
    Feed f;
    f.clearTimes(3);
    const auto events = f.scan(obstacleSide(8.0), faultSide());
    CHECK(f.monitor.getSafetyState() == S::SensorFault);
    CHECK(f.monitor.obstacleLatched());
    CHECK(f.monitor.faultLatched());
    CHECK(types(events) == (std::vector<E>{E::SafetyLocked, E::SensorFault, E::ObstacleDetected}));
    f.clearTimes(3);
    CHECK(types(std::vector<SafetyEvent>(f.all.end() - 3, f.all.end())) ==
          (std::vector<E>{E::ObstacleCleared, E::SensorRecovered, E::SafetyReleased}));
}

TEST_CASE("safety: fault after an obstacle moves to SENSOR_FAULT; obstacle after a fault keeps SENSOR_FAULT") {
    Feed f;
    f.scan(obstacleSide(), clearSide());
    CHECK(f.monitor.getSafetyState() == S::ObstacleDetected);
    auto events = f.scan(faultSide(), clearSide());
    CHECK(types(events) == std::vector<E>{E::SensorFault});
    CHECK(f.monitor.getSafetyState() == S::SensorFault);

    Feed g;
    g.scan(faultSide(), clearSide());
    events = g.scan(obstacleSide(), clearSide());
    CHECK(types(events) == std::vector<E>{E::ObstacleDetected});
    CHECK(g.monitor.getSafetyState() == S::SensorFault);  // the fault still needs recovery
}

// ── sequence and invalidation ───────────────────────────────────────────

TEST_CASE("safety: repeated or skipped scan sequence numbers do not count as consecutive") {
    ObstacleSafetyMonitor m;
    ObstacleReport r;
    r.left = clearSide();
    r.right = clearSide();
    r.sequence = 1;
    m.onScan(r);
    m.onScan(r);  // same scan delivered twice
    CHECK(m.getConsecutiveClearCount() == 0);
    r.sequence = 2;
    m.onScan(r);
    r.sequence = 3;
    m.onScan(r);
    r.sequence = 5;  // scan 4 was missed
    m.onScan(r);
    CHECK(!m.isMovementPermitted());
    CHECK(m.getConsecutiveClearCount() == 0);
    CHECK(m.lastDetail().find("does not follow") != std::string::npos);
    for (std::uint64_t s = 6; s <= 8; ++s) {
        r.sequence = s;
        m.onScan(r);
    }
    CHECK(m.isMovementPermitted());

    r.sequence = 4;  // a stale scan arriving late revokes permission
    m.onScan(r);
    CHECK(!m.isMovementPermitted());
}

TEST_CASE("safety: an out-of-order scan that shows an obstacle is still honoured") {
    ObstacleSafetyMonitor m;
    ObstacleReport r;
    r.sequence = 10;
    r.left = clearSide();
    r.right = clearSide();
    m.onScan(r);
    r.sequence = 7;
    r.left = obstacleSide();
    m.onScan(r);
    CHECK(m.getSafetyState() == S::ObstacleDetected);
}

TEST_CASE("safety: invalidate() locks and resets the counter (for a later watchdog)") {
    Feed f;
    f.clearTimes(3);
    const auto events = f.monitor.invalidate("no scan for 500 ms");
    CHECK(!f.monitor.isMovementPermitted());
    CHECK(f.monitor.getConsecutiveClearCount() == 0);
    CHECK(types(events) == std::vector<E>{E::SafetyLocked});
    CHECK(events.size() > 0 && !events[0].scan.has_value());
    CHECK(events.size() > 0 && events[0].detail.find("no scan for 500 ms") != std::string::npos);
    CHECK(f.monitor.invalidate("again").empty());  // already locked: no repeat
}

// ── configuration ───────────────────────────────────────────────────────

TEST_CASE("safety: invalid configuration is rejected") {
    auto invalid = [](SafetyMonitorConfig c) {
        CHECK_THROWS_AS(validateSafetyMonitorConfig(c), SafetyMonitorConfigError);
        CHECK_THROWS_AS(ObstacleSafetyMonitor(c), SafetyMonitorConfigError);
    };
    CHECK_NOTHROW(ObstacleSafetyMonitor(SafetyMonitorConfig{}));
    SafetyMonitorConfig c;
    c.requiredClearScans = 0;
    invalid(c);
    c.requiredClearScans = 2;  // fewer than the mandated three
    invalid(c);
    c.requiredClearScans = 51;
    invalid(c);
    c = SafetyMonitorConfig{};
    c.thresholdCm = 0.0;
    invalid(c);
    c.thresholdCm = -1.0;
    invalid(c);
    c.thresholdCm = std::numeric_limits<double>::quiet_NaN();
    invalid(c);
    c.thresholdCm = std::numeric_limits<double>::infinity();
    invalid(c);
}

TEST_CASE("safety: event names match the agreed protocol names") {
    CHECK(std::string(toString(E::ObstacleDetected)) == "OBSTACLE_DETECTED");
    CHECK(std::string(toString(E::ObstacleCleared)) == "OBSTACLE_CLEARED");
    CHECK(std::string(toString(E::SensorFault)) == "SENSOR_FAULT");
    CHECK(std::string(toString(E::SensorRecovered)) == "SENSOR_RECOVERED");
    CHECK(std::string(toString(E::SafetyLocked)) == "SAFETY_LOCKED");
    CHECK(std::string(toString(E::SafetyReleased)) == "SAFETY_RELEASED");
    CHECK(std::string(toString(S::Locked)) == "LOCKED");
    CHECK(std::string(toString(S::Clear)) == "CLEAR");
    CHECK(std::string(toString(S::ObstacleDetected)) == "OBSTACLE_DETECTED");
    CHECK(std::string(toString(S::SensorFault)) == "SENSOR_FAULT");
}

TEST_CASE("safety: identical scan sequences give identical states and events (deterministic)") {
    auto run = [] {
        Feed f;
        f.clearTimes(3);
        f.scan(obstacleSide(), faultSide());
        f.scan(unknownSide(), clearSide());
        f.clearTimes(4);
        f.scan(clearSide(), obstacleSide());
        return std::make_pair(types(f.all), f.monitor.getSafetyState());
    };
    CHECK(run() == run());
}

// ── end to end with the Phase 4 detector, motors present but untouched ──

TEST_CASE("safety: real detector scans unlock after three clear scans and the motors never start") {
    testrig::UltrasonicRig rig;
    MockPwmChannel leftPwm{"PWMA"};
    MockPwmChannel rightPwm{"PWMB"};
    TB6612MotorDriver motors(rig.manager, leftPwm, rightPwm);
    UltrasonicSensor left(rig.manager, rig.clock, leftUltrasonicConfig());
    UltrasonicSensor right(rig.manager, rig.clock, rightUltrasonicConfig());
    ObstacleDetector detector(left, right, rig.clock, ObstacleConfig{});
    ObstacleSafetyMonitor monitor;

    auto scanAt = [&](double l, double r) {
        rig.left(EchoScenario::forDistance(l));
        rig.right(EchoScenario::forDistance(r));
        return monitor.onScan(detector.scan());
    };

    scanAt(100.0, 120.0);
    scanAt(100.0, 120.0);
    CHECK(!monitor.isMovementPermitted());
    CHECK(types(scanAt(100.0, 120.0)) == std::vector<E>{E::SafetyReleased});
    CHECK(monitor.isMovementPermitted());

    CHECK(types(scanAt(15.0, 120.0)) == (std::vector<E>{E::SafetyLocked, E::ObstacleDetected}));
    rig.right(EchoScenario::noEcho());
    rig.left(EchoScenario::forDistance(100.0));
    CHECK(types(monitor.onScan(detector.scan())) == std::vector<E>{E::SensorFault});
    for (int i = 0; i < 3; ++i) {
        scanAt(100.0, 120.0);
    }
    CHECK(monitor.isMovementPermitted());

    // Releasing the lock never moved anything.
    CHECK(!leftPwm.wasEverNonZero());
    CHECK(!rightPwm.wasEverNonZero());
    CHECK(!motors.status().emergencyStopLatched);
    for (const PinRole pin : {PinRole::MotorStandby, PinRole::MotorPwmA, PinRole::MotorAIn1, PinRole::MotorAIn2,
                              PinRole::MotorPwmB, PinRole::MotorBIn1, PinRole::MotorBIn2}) {
        CHECK(!rig.gpio.wasEverHigh(bcm(pin)));
    }
}

TEST_CASE("safety: a side the detector did not call Clear never counts as clear, even with a valid distance") {
    Feed f;
    for (int i = 0; i < 5; ++i) {
        f.scan(makeSide(SideState::Unknown, UltrasonicStatus::Valid, 100.0), clearSide());
    }
    CHECK(!f.monitor.isMovementPermitted());
    CHECK(f.monitor.getConsecutiveClearCount() == 0);
    CHECK(f.monitor.lastAssessment() == ScanAssessment::Unknown);
}

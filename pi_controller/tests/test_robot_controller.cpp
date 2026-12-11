#include "TestHarness.h"
#include "ControllerRig.h"

#include "payirbot/ObstacleSafetyMonitor.h"

#include <chrono>
#include <string>

using namespace payirbot;
using namespace std::chrono_literals;
using testrig::bcm;
using testrig::ControllerRig;

// ── startup ─────────────────────────────────────────────────────────────

TEST_CASE("controller: starts IDLE, locked, motors at zero, STBY LOW") {
    ControllerRig rig;
    const ControllerStatus s = rig.controller.status();
    CHECK(s.state == RobotState::Idle);
    CHECK(!s.movementPermitted);
    CHECK(s.safetyState == SafetyState::Locked);
    CHECK(s.motorPowerLocked);
    CHECK(!s.scanAge.has_value());
    rig.controller.step();
    CHECK(rig.motorsStopped());
    CHECK(!rig.leftPwm.wasEverNonZero());
    CHECK(rig.stbyNeverHigh());
}

TEST_CASE("controller: START refused before any scan, after one and after two clear scans") {
    ControllerRig rig;
    CommandResult r = rig.controller.start();
    CHECK(!r.ok);
    CHECK(r.code == "NOT_PERMITTED");
    CHECK(r.message.find("none yet") != std::string::npos);
    rig.scans(1);
    CHECK(rig.controller.start().code == "NOT_PERMITTED");
    rig.scans(1);
    r = rig.controller.start();
    CHECK(r.code == "NOT_PERMITTED");
    CHECK(r.message.find("2/3") != std::string::npos);
    rig.controller.step();
    CHECK(rig.motorsStopped());
    CHECK(!rig.leftPwm.wasEverNonZero());
    rig.scans(1);
    CHECK(rig.controller.status().movementPermitted);
    // Permission alone never moves the robot.
    for (int i = 0; i < 10; ++i) {
        rig.controller.step();
    }
    CHECK(rig.controller.status().state == RobotState::Idle);
    CHECK(!rig.leftPwm.wasEverNonZero());
    CHECK(rig.controller.start().ok);
}

// ── line following ──────────────────────────────────────────────────────

TEST_CASE("controller: centred line drives both tracks at base speed") {
    ControllerRig rig;
    rig.startFollowing();
    CHECK(rig.controller.status().state == RobotState::LineFollowing);
    CHECK(rig.motorsStopped());  // speeds are applied by the next step, not by START
    rig.controller.step();
    CHECK(rig.leftDuty() == 0.25);
    CHECK(rig.rightDuty() == 0.25);
    CHECK(rig.stbyNeverHigh());
}

TEST_CASE("controller: steering follows the line position") {
    ControllerRig rig;
    rig.startFollowing();
    rig.setLine(0b01000);  // line left of centre
    rig.controller.step();
    CHECK(rig.leftDuty() < rig.rightDuty());
    rig.setLine(0b00010);  // right of centre
    rig.controller.step();
    CHECK(rig.leftDuty() > rig.rightDuty());
    const auto line = rig.controller.diagnostics().lastLine;
    CHECK(line.has_value() && line->status == LineStatus::Detected);
}

TEST_CASE("controller: lost line stops in LINE_LOST and needs RESUME") {
    ControllerRig rig;
    rig.startFollowing();
    rig.controller.step();
    rig.setLine(0b00000);
    rig.controller.step();
    CHECK(rig.controller.status().state == RobotState::LineLost);
    CHECK(rig.motorsStopped());
    rig.setLine(0b00100);  // line is back: still no automatic restart
    for (int i = 0; i < 5; ++i) {
        rig.controller.step();
    }
    CHECK(rig.controller.status().state == RobotState::LineLost);
    CHECK(rig.motorsStopped());
    CHECK(rig.controller.resume().ok);
    rig.controller.step();
    CHECK(rig.leftDuty() > 0.0);
}

TEST_CASE("controller: ambiguous line (all sensors active) stops in LINE_LOST") {
    ControllerRig rig;
    rig.startFollowing();
    rig.setLine(0b11111);
    rig.controller.step();
    CHECK(rig.controller.status().state == RobotState::LineLost);
    CHECK(rig.controller.status().stateReason.find("ALL_ACTIVE") != std::string::npos);
    CHECK(rig.motorsStopped());
}

// ── obstacle safety ─────────────────────────────────────────────────────

TEST_CASE("controller: an obstacle scan stops the motors immediately (no step needed)") {
    ControllerRig rig;
    rig.startFollowing();
    rig.controller.step();
    CHECK(rig.leftDuty() > 0.0);
    rig.setObstacles(12.0, 100.0);
    rig.scans(1);
    CHECK(rig.motorsStopped());
    CHECK(rig.controller.status().state == RobotState::SafetyStop);
    CHECK(rig.controller.status().safetyState == SafetyState::ObstacleDetected);
    CHECK(rig.hasEvent("OBSTACLE_DETECTED"));
    CHECK(rig.hasEvent("SAFETY_LOCKED"));
}

TEST_CASE("controller: after the obstacle clears the robot stays stopped until RESUME") {
    ControllerRig rig;
    rig.startFollowing();
    rig.controller.step();
    rig.setObstacles(10.0, 10.0);
    rig.scans(1);
    rig.setObstacles(100.0, 100.0);
    rig.scans(2);
    CHECK(rig.controller.resume().code == "NOT_PERMITTED");  // only 2 clear scans
    rig.scans(1);
    CHECK(rig.controller.status().movementPermitted);
    CHECK(rig.hasEvent("OBSTACLE_CLEARED"));
    for (int i = 0; i < 20; ++i) {
        rig.controller.step();
    }
    CHECK(rig.controller.status().state == RobotState::SafetyStop);
    CHECK(rig.motorsStopped());
    CHECK(rig.controller.resume().ok);
    rig.controller.step();
    CHECK(rig.leftDuty() == 0.25);
}

TEST_CASE("controller: a sensor fault stops the robot with SENSOR_FAULT") {
    ControllerRig rig;
    rig.startFollowing();
    rig.controller.step();
    rig.right(EchoScenario::noEcho());
    rig.scans(1);
    CHECK(rig.motorsStopped());
    CHECK(rig.controller.status().state == RobotState::SafetyStop);
    CHECK(rig.controller.status().safetyState == SafetyState::SensorFault);
    CHECK(rig.controller.status().faultLatched);
    CHECK(rig.controller.resume().code == "NOT_PERMITTED");
}

// ── watchdog ────────────────────────────────────────────────────────────

TEST_CASE("controller: watchdog stops the robot when scans stop arriving") {
    ControllerRig rig;
    rig.startFollowing();
    rig.controller.step();
    CHECK(rig.leftDuty() > 0.0);
    rig.clock.advance(490ms);
    rig.controller.step();
    CHECK(rig.controller.status().state == RobotState::LineFollowing);  // still fresh
    rig.clock.advance(20ms);
    rig.controller.step();
    CHECK(rig.motorsStopped());
    CHECK(rig.controller.status().state == RobotState::SafetyStop);
    CHECK(!rig.controller.status().scanFresh);
    CHECK(!rig.controller.status().movementPermitted);
    CHECK(rig.controller.status().consecutiveClearScans == 0);
    CHECK(rig.hasEvent("SCAN_STALE"));
    CHECK(rig.hasEvent("SAFETY_LOCKED"));
}

TEST_CASE("controller: recovery after a stale period needs three fresh clear scans and RESUME") {
    ControllerRig rig;
    rig.startFollowing();
    rig.clock.advance(600ms);
    rig.controller.step();
    rig.scans(1);
    CHECK(rig.hasEvent("SCAN_FRESH"));
    CHECK(rig.controller.status().consecutiveClearScans == 1);
    CHECK(rig.controller.resume().code == "NOT_PERMITTED");
    rig.scans(2);
    CHECK(rig.controller.status().movementPermitted);
    rig.controller.step();
    CHECK(rig.controller.status().state == RobotState::SafetyStop);  // no automatic restart
    CHECK(rig.motorsStopped());
    CHECK(rig.controller.resume().ok);
}

TEST_CASE("controller: watchdog keeps the counter at zero while scans stay stale") {
    ControllerRig rig;
    rig.scans(2);
    rig.clock.advance(1s);
    rig.controller.step();
    CHECK(rig.controller.status().consecutiveClearScans == 0);
    rig.controller.step();
    rig.controller.step();
    CHECK(rig.controller.status().consecutiveClearScans == 0);
    rig.scans(1);
    CHECK(rig.controller.status().consecutiveClearScans == 1);
}

TEST_CASE("controller: START is refused when the last scan is stale, even if the monitor had released") {
    ControllerRig rig;
    rig.scans(3);
    CHECK(rig.controller.status().movementPermitted);
    rig.clock.advance(600ms);
    const CommandResult r = rig.controller.start();
    CHECK(!r.ok);
    CHECK(r.code == "NOT_PERMITTED");
    CHECK(r.message.find("no fresh obstacle scan") != std::string::npos);
    CHECK(!rig.controller.status().movementPermitted);
}

// ── emergency stop and errors ───────────────────────────────────────────

TEST_CASE("controller: emergency stop overrides everything until RESET") {
    ControllerRig rig;
    rig.startFollowing();
    rig.controller.step();
    CHECK(rig.controller.emergencyStop().ok);
    CHECK(rig.motorsStopped());
    CHECK(rig.controller.status().state == RobotState::EmergencyStop);
    CHECK(rig.controller.status().motorEmergencyStopLatched);
    rig.scans(3);
    for (int i = 0; i < 5; ++i) {
        rig.controller.step();
    }
    CHECK(rig.motorsStopped());
    CHECK(rig.controller.start().code == "EMERGENCY_STOP_ACTIVE");
    CHECK(rig.controller.resume().code == "EMERGENCY_STOP_ACTIVE");
    CHECK(rig.controller.stop().ok);  // stopping is always allowed...
    CHECK(rig.controller.status().state == RobotState::EmergencyStop);  // ...but does not unlatch
    CHECK(rig.controller.reset().ok);
    CHECK(rig.controller.status().state == RobotState::Idle);
    CHECK(rig.motorsStopped());
    CHECK(!rig.controller.status().motorEmergencyStopLatched);
    CHECK(rig.controller.start().ok);  // scans are still fresh and clear
    CHECK(rig.stbyNeverHigh());
}

TEST_CASE("controller: emergency stop works from every state") {
    ControllerRig idle;
    CHECK(idle.controller.emergencyStop().ok);
    CHECK(idle.controller.status().state == RobotState::EmergencyStop);

    ControllerRig safety;
    safety.startFollowing();
    safety.setObstacles(5.0, 5.0);
    safety.scans(1);
    CHECK(safety.controller.emergencyStop().ok);
    CHECK(safety.controller.status().state == RobotState::EmergencyStop);
    CHECK(safety.controller.emergencyStop().ok);  // repeated: still latched
}

TEST_CASE("controller: a line sensor read failure enters ERROR with motors latched off") {
    ControllerRig rig;
    rig.startFollowing();
    rig.controller.step();
    CHECK(rig.leftDuty() > 0.0);
    rig.gpio.failReadOf(bcm(PinRole::IrS3));
    rig.controller.step();
    CHECK(rig.controller.status().state == RobotState::Error);
    CHECK(rig.motorsStopped());
    CHECK(rig.controller.status().motorEmergencyStopLatched);
    CHECK(rig.controller.status().stateReason.find("IR_S3") != std::string::npos);
    CHECK(rig.controller.start().code == "CONTROLLER_ERROR");
    rig.controller.step();
    CHECK(rig.motorsStopped());
    CHECK(rig.controller.reset().ok);
    CHECK(rig.controller.status().state == RobotState::Idle);
}

TEST_CASE("controller: an external error (e.g. scan thread) enters ERROR") {
    ControllerRig rig;
    rig.startFollowing();
    rig.controller.step();
    rig.controller.reportExternalError("scan thread: boom");
    CHECK(rig.motorsStopped());
    CHECK(rig.controller.status().state == RobotState::Error);
}

TEST_CASE("controller: a motor driver failure inside a command enters ERROR, not a crash") {
    ControllerRig rig;
    rig.startFollowing();
    rig.leftPwm.failNextDutyWrites(5);
    CHECK_NOTHROW(rig.controller.step());
    CHECK(rig.controller.status().state == RobotState::Error);
    CHECK(rig.controller.status().motorEmergencyStopLatched);
}

// ── clients ─────────────────────────────────────────────────────────────

TEST_CASE("controller: the controlling client disconnecting stops the robot") {
    ControllerRig rig;
    rig.startFollowing(7);
    rig.controller.step();
    CHECK(rig.leftDuty() > 0.0);
    rig.controller.clientDisconnected(8);  // someone else: no effect
    rig.controller.step();
    CHECK(rig.controller.status().state == RobotState::LineFollowing);
    rig.controller.clientDisconnected(7);
    CHECK(rig.motorsStopped());
    CHECK(rig.controller.status().state == RobotState::Idle);
    CHECK(rig.controller.status().stateReason.find("disconnected") != std::string::npos);
}

TEST_CASE("controller: the controlling client must keep sending (heartbeat timeout)") {
    RobotControllerConfig config;
    config.clientTimeout = 300ms;
    ControllerRig rig(config);
    rig.startFollowing(7);
    for (int i = 0; i < 6; ++i) {  // ~130 ms per scan, with heartbeats
        rig.scans(1);
        rig.controller.noteClientActivity(7);
        rig.controller.step();
    }
    CHECK(rig.controller.status().state == RobotState::LineFollowing);
    rig.controller.noteClientActivity(8);  // another client's activity does not count
    rig.scans(3);
    rig.controller.step();
    CHECK(rig.controller.status().state == RobotState::Idle);
    CHECK(rig.motorsStopped());
    CHECK(rig.controller.status().stateReason.find("sent nothing") != std::string::npos);
}

TEST_CASE("controller: local commands are not subject to the heartbeat") {
    RobotControllerConfig config;
    config.clientTimeout = 300ms;
    ControllerRig rig(config);
    rig.startFollowing();
    rig.scans(5);
    rig.controller.step();
    CHECK(rig.controller.status().state == RobotState::LineFollowing);
}

// ── command validity ────────────────────────────────────────────────────

TEST_CASE("controller: commands are only accepted in the states they make sense in") {
    ControllerRig rig;
    CHECK(rig.controller.resume().code == "INVALID_STATE");
    CHECK(rig.controller.reset().code == "INVALID_STATE");
    rig.startFollowing();
    CHECK(rig.controller.start().code == "INVALID_STATE");
    CHECK(rig.controller.stop().ok);
    CHECK(rig.controller.status().state == RobotState::Idle);
    CHECK(rig.motorsStopped());
    CHECK(rig.controller.stop().ok);  // idempotent
}

TEST_CASE("controller: STOP from every moving or held state goes to IDLE with motors off") {
    ControllerRig rig;
    rig.startFollowing();
    rig.controller.step();
    rig.controller.stop();
    CHECK(rig.controller.status().state == RobotState::Idle);
    CHECK(rig.motorsStopped());
    rig.controller.start();
    rig.setObstacles(5.0, 100.0);
    rig.scans(1);
    CHECK(rig.controller.stop().ok);
    CHECK(rig.controller.status().state == RobotState::Idle);
}

// ── configuration ───────────────────────────────────────────────────────

TEST_CASE("controller: one shared obstacle threshold drives detector and monitor") {
    RobotControllerConfig config;
    config.obstacleThresholdCm = 40.0;
    ControllerRig rig(config);
    CHECK(rig.controller.obstacleConfig().thresholdCm == 40.0);
    CHECK(rig.controller.safetyMonitorConfig().thresholdCm == 40.0);
    CHECK(obstacleConfigFor(config).thresholdCm == safetyMonitorConfigFor(config).thresholdCm);
    rig.setObstacles(35.0, 100.0);  // clear at 25 cm, an obstacle at 40 cm
    rig.scans(3);
    CHECK(!rig.controller.status().movementPermitted);
    CHECK(rig.controller.status().safetyState == SafetyState::ObstacleDetected);
    CHECK(rig.controller.status().obstacleThresholdCm == 40.0);
}

TEST_CASE("controller: invalid configuration is rejected") {
    auto expectThrow = [](RobotControllerConfig c) {
        bool threw = false;
        try {
            ControllerRig rig(c);
        } catch (const std::invalid_argument&) {
            threw = true;
        }
        CHECK(threw);
    };
    RobotControllerConfig c;
    c.scanTimeout = 150ms;  // shorter than one worst-case scan (~190 ms)
    expectThrow(c);
    c = RobotControllerConfig{};
    c.scanTimeout = 10001ms;
    expectThrow(c);
    c = RobotControllerConfig{};
    c.clientTimeout = 50ms;
    expectThrow(c);
    c = RobotControllerConfig{};
    c.clientTimeout = 60001ms;
    expectThrow(c);
    c = RobotControllerConfig{};
    c.obstacleThresholdCm = 1.0;  // below the sensors' minimum range
    expectThrow(c);
    c = RobotControllerConfig{};
    c.requiredClearScans = 2;
    expectThrow(c);
    c = RobotControllerConfig{};
    c.lineFollower.baseSpeed = 2.0;
    expectThrow(c);
}

// ── shutdown ────────────────────────────────────────────────────────────

TEST_CASE("controller: shutdown stops the motors and refuses further movement") {
    ControllerRig rig;
    rig.startFollowing();
    rig.controller.step();
    rig.controller.shutdown();
    CHECK(rig.motorsStopped());
    CHECK(rig.controller.start().code == "SHUT_DOWN");
    rig.controller.step();
    rig.scans(3);
    CHECK(rig.motorsStopped());
    rig.controller.shutdown();  // idempotent
}

TEST_CASE("controller: PWM is non-zero only while LINE_FOLLOWING is permitted") {
    ControllerRig rig;
    // Drive a full scenario and check every duty value against the state it was written in.
    rig.scans(3);
    rig.controller.start();
    rig.controller.step();
    rig.setObstacles(10.0, 100.0);
    rig.scans(1);
    rig.setObstacles(100.0, 100.0);
    rig.scans(3);
    rig.controller.step();
    rig.controller.resume();
    rig.controller.step();
    rig.controller.emergencyStop();
    rig.controller.step();
    rig.controller.reset();
    rig.controller.shutdown();
    // Exactly two moving steps happened; every other duty write was zero.
    std::size_t nonZero = 0;
    for (const double d : rig.leftPwm.dutyHistory()) {
        nonZero += d > 0.0 ? 1u : 0u;
    }
    CHECK(nonZero == 2);
    CHECK(rig.motorsStopped());
    CHECK(rig.stbyNeverHigh());
}

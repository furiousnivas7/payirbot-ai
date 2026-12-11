// Phase 7: safety under interleaved activity, timeout boundaries, and a
// seeded invariant check. Mock hardware only; STBY stays LOW throughout.
//
// Interleaving: the controller's obstacle scan runs WITHOUT the controller
// mutex (only its result is applied under it), so in the real runtime the
// main thread's commands can land while a scan is in flight. HookClock runs a
// callback inside the scan's inter-sensor wait (a sleep of >= 1 ms), i.e.
// after the scan started and before its result is applied. That reproduces
// each race deterministically, without real threads or timing.

#include "TestHarness.h"
#include "ControllerRig.h"

#include "payirbot/Json.h"
#include "payirbot/RobotCommandProtocol.h"

#include <chrono>
#include <cstdint>
#include <functional>
#include <iostream>
#include <string>

using namespace payirbot;
using namespace std::chrono_literals;
using testrig::ControllerRig;

namespace {

// Forwards to the rig's MockClock; fires `hook` once, inside the first
// sleep of at least 1 ms (the scan's inter-sensor gap).
struct HookClock : testrig::ClockAdapter {
    std::function<void()> hook;
    int fired = 0;
    Duration now() override { return inner->now(); }
    void sleepFor(Duration d) override {
        inner->sleepFor(d);
        if (hook && d >= 1ms) {
            auto h = std::move(hook);
            hook = nullptr;
            ++fired;
            h();
        }
    }
};

// Reads the rig's MockClock without advancing it, so the controller's
// timestamps are exactly the test's (for boundary tests).
struct FrozenClock : testrig::ClockAdapter {
    Duration now() override { return inner->peekNow(); }
    void sleepFor(Duration d) override { inner->sleepFor(d); }
};

struct HookHolder {
    HookClock hookClock;
};
struct HookRig : HookHolder, ControllerRig {
    HookRig() : ControllerRig({}, &hookClock) {}
    void duringNextScan(std::function<void()> fn) { hookClock.hook = std::move(fn); }
};

struct FrozenHolder {
    FrozenClock frozen;
};
struct BoundaryRig : FrozenHolder, ControllerRig {
    BoundaryRig() : ControllerRig({}, &frozen) {}

    // Re-applies the last real (clear) scan with the next sequence number:
    // a valid fresh clear scan that does not move the clock.
    void feedClearScan() {
        const auto d = controller.diagnostics();
        if (!d.lastScan) {
            return;
        }
        ObstacleReport r = *d.lastScan;
        r.sequence += 1;
        controller.onObstacleScan(r);
    }
};

RobotState stateOf(const ControllerRig& rig) {
    return rig.controller.status().state;
}

// Moving: three clear scans, START, one control step.
template <typename Rig>
void moving(Rig& rig, ClientId client = kLocalClient) {
    rig.startFollowing(client);
    rig.controller.step();
}

}  // namespace

// ── 1. Commands landing in the middle of an obstacle scan ──────────────────

TEST_CASE("p7 interleave: EMERGENCY_STOP mid-scan during line following wins over the scan result") {
    HookRig rig;
    moving(rig);
    CHECK(rig.leftDuty() > 0.0);
    rig.setObstacles(10.0, 100.0);  // the in-flight scan will report an obstacle
    rig.duringNextScan([&] {
        CHECK(rig.controller.emergencyStop().ok);
        CHECK(rig.motorsStopped());  // immediately, not at the next step
    });
    rig.controller.scanObstacles();
    CHECK(rig.hookClock.fired == 1);
    CHECK(stateOf(rig) == RobotState::EmergencyStop);  // the obstacle did not overwrite it
    CHECK(rig.motorsStopped());
    rig.setObstacles(100.0, 100.0);
    rig.scans(4);
    rig.controller.step();
    CHECK(stateOf(rig) == RobotState::EmergencyStop);
    CHECK(rig.motorsStopped());
    CHECK(rig.controller.start().code == "EMERGENCY_STOP_ACTIVE");
    CHECK(rig.controller.resume().code == "EMERGENCY_STOP_ACTIVE");
    CHECK(rig.controller.reset().ok);
    rig.controller.step();
    CHECK(stateOf(rig) == RobotState::Idle);  // RESET never restarts the motors
    CHECK(rig.motorsStopped());
    CHECK(rig.stbyNeverHigh());
}

TEST_CASE("p7 interleave: STOP mid-scan; the completing clear scan does not restart") {
    HookRig rig;
    moving(rig);
    CHECK(rig.leftDuty() > 0.0);
    rig.duringNextScan([&] { CHECK(rig.controller.stop().ok); });
    rig.controller.scanObstacles();
    CHECK(rig.hookClock.fired == 1);
    CHECK(stateOf(rig) == RobotState::Idle);
    CHECK(rig.motorsStopped());
    rig.scans(2);
    rig.controller.step();
    CHECK(stateOf(rig) == RobotState::Idle);
    CHECK(rig.motorsStopped());
    CHECK(rig.controller.resume().code == "INVALID_STATE");
    CHECK(rig.stbyNeverHigh());
}

TEST_CASE("p7 interleave: START accepted just before a faulting scan completes is revoked before any duty") {
    HookRig rig;
    rig.scans(3);  // permitted
    rig.left(EchoScenario::noEcho());  // the next scan faults (left side)
    bool startedOk = false;
    rig.duringNextScan([&] { startedOk = rig.controller.start().ok; });
    rig.controller.scanObstacles();
    CHECK(startedOk);  // permission was still valid when START arrived
    CHECK(stateOf(rig) == RobotState::SafetyStop);  // the fault revoked it as the scan landed
    CHECK(rig.controller.status().safetyState == SafetyState::SensorFault);
    CHECK(!rig.leftPwm.wasEverNonZero());  // no step ran in between: never moved
    rig.controller.step();
    CHECK(rig.motorsStopped());
    CHECK(rig.stbyNeverHigh());
}

TEST_CASE("p7 interleave: START during a sensor fault is refused until three valid clear scans") {
    HookRig rig;
    rig.left(EchoScenario::noEcho());
    rig.scans(1);
    CHECK(rig.controller.status().safetyState == SafetyState::SensorFault);
    rig.setObstacles(100.0, 100.0);
    CommandResult midScan;
    rig.duringNextScan([&] { midScan = rig.controller.start(); });
    rig.controller.scanObstacles();  // clear scan 1 of 3
    CHECK(midScan.code == "NOT_PERMITTED");
    CHECK(rig.controller.start().code == "NOT_PERMITTED");
    rig.scans(1);  // 2 of 3
    CHECK(rig.controller.start().code == "NOT_PERMITTED");
    CHECK(!rig.leftPwm.wasEverNonZero());
    rig.scans(1);  // 3 of 3
    CHECK(rig.controller.start().ok);
    CHECK(rig.stbyNeverHigh());
}

TEST_CASE("p7 interleave: RESUME during recovery is refused; recovery itself never restarts") {
    HookRig rig;
    moving(rig);
    rig.setObstacles(10.0, 100.0);
    rig.scans(1);
    CHECK(stateOf(rig) == RobotState::SafetyStop);
    CHECK(rig.motorsStopped());
    rig.setObstacles(100.0, 100.0);
    rig.scans(2);  // 2 of 3 clear
    CommandResult midScan;
    rig.duringNextScan([&] { midScan = rig.controller.resume(); });
    rig.controller.scanObstacles();  // 3 of 3 lands after the RESUME attempt
    CHECK(midScan.code == "NOT_PERMITTED");
    CHECK(rig.controller.status().movementPermitted);
    rig.controller.step();
    CHECK(stateOf(rig) == RobotState::SafetyStop);  // permitted, but nobody asked to move
    CHECK(rig.motorsStopped());
    CHECK(rig.controller.resume().ok);
    rig.controller.step();
    CHECK(rig.leftDuty() > 0.0);
    CHECK(rig.stbyNeverHigh());
}

TEST_CASE("p7 interleave: controlling client disconnects mid-scan during movement") {
    HookRig rig;
    moving(rig, 7);
    CHECK(rig.leftDuty() > 0.0);
    rig.duringNextScan([&] { rig.controller.clientDisconnected(7); });
    rig.controller.scanObstacles();
    CHECK(stateOf(rig) == RobotState::Idle);
    CHECK(rig.motorsStopped());
    CHECK(!rig.controller.status().controllingClient.has_value());
    rig.scans(1);
    rig.controller.step();
    CHECK(rig.motorsStopped());
    CHECK(rig.stbyNeverHigh());
}

TEST_CASE("p7 interleave: watchdog expires mid-scan during movement; the late scan does not restore motion") {
    HookRig rig;
    moving(rig);
    CHECK(rig.leftDuty() > 0.0);
    rig.duringNextScan([&] {
        rig.clock.advance(600ms);  // the scan stalls past the 500 ms limit
        rig.controller.step();
        CHECK(stateOf(rig) == RobotState::SafetyStop);
        CHECK(rig.motorsStopped());
    });
    rig.controller.scanObstacles();  // arrives late: counts as clear scan 1 of 3
    CHECK(rig.hasEvent("SCAN_STALE"));
    CHECK(stateOf(rig) == RobotState::SafetyStop);
    CHECK(rig.controller.status().consecutiveClearScans == 1);
    rig.controller.step();
    CHECK(rig.motorsStopped());
    CHECK(rig.controller.resume().code == "NOT_PERMITTED");
    rig.scans(2);
    CHECK(rig.motorsStopped());  // released, still not moving by itself
    CHECK(rig.controller.resume().ok);
    CHECK(rig.stbyNeverHigh());
}

TEST_CASE("p7 interleave: shutdown mid-scan; the completing scan and later commands are ignored") {
    HookRig rig;
    moving(rig);
    rig.duringNextScan([&] { rig.controller.shutdown(); });
    rig.controller.scanObstacles();
    CHECK(rig.motorsStopped());
    CHECK(rig.controller.start().code == "SHUT_DOWN");
    CHECK(rig.controller.resume().code == "SHUT_DOWN");
    rig.controller.step();
    CHECK(rig.motorsStopped());
    CHECK(rig.stbyNeverHigh());
}

// ── 2. Timeout boundaries (exact timestamps) ───────────────────────────────

TEST_CASE("p7 boundary: sensor watchdog at 500 ms - 1 us / exactly 500 ms / 500 ms + 1 us") {
    BoundaryRig rig;
    rig.scans(3);
    CHECK(rig.controller.start().ok);
    rig.controller.step();
    CHECK(rig.leftDuty() > 0.0);
    rig.clock.advance(500ms - 1us);
    rig.controller.step();
    CHECK(stateOf(rig) == RobotState::LineFollowing);
    CHECK(rig.leftDuty() > 0.0);
    rig.clock.advance(1us);  // age exactly 500 ms: still fresh (limit is inclusive)
    CHECK(rig.controller.status().scanFresh);
    rig.controller.step();
    CHECK(stateOf(rig) == RobotState::LineFollowing);
    CHECK(!rig.hasEvent("SCAN_STALE"));
    rig.clock.advance(1us);  // 500 ms + 1 us: stale
    CHECK(!rig.controller.status().scanFresh);
    rig.controller.step();
    CHECK(stateOf(rig) == RobotState::SafetyStop);
    CHECK(rig.motorsStopped());
    CHECK(rig.hasEvent("SCAN_STALE"));
    CHECK(rig.stbyNeverHigh());
}

TEST_CASE("p7 boundary: START freshness at exactly 500 ms vs 500 ms + 1 us") {
    {
        BoundaryRig rig;
        rig.scans(3);
        rig.clock.advance(500ms);
        CHECK(rig.controller.start().ok);
    }
    {
        BoundaryRig rig;
        rig.scans(3);
        rig.clock.advance(500ms + 1us);
        CHECK(rig.controller.start().code == "NOT_PERMITTED");
        rig.feedClearScan();  // fresh again, but the stale period reset the count
        CHECK(rig.controller.start().code == "NOT_PERMITTED");
        rig.feedClearScan();
        rig.feedClearScan();
        CHECK(rig.controller.start().ok);
        CHECK(rig.stbyNeverHigh());
    }
}

TEST_CASE("p7 boundary: client heartbeat at 2000 ms - 1 us / exactly 2000 ms / 2000 ms + 1 us") {
    BoundaryRig rig;
    rig.scans(3);
    CHECK(rig.controller.start(5).ok);  // client 5's activity: now
    rig.controller.step();
    CHECK(rig.leftDuty() > 0.0);
    for (int i = 0; i < 19; ++i) {  // 1900 ms, scans kept fresh, no heartbeat
        rig.clock.advance(100ms);
        rig.feedClearScan();
        rig.controller.step();
    }
    rig.clock.advance(100ms - 1us);
    rig.feedClearScan();
    rig.controller.step();
    CHECK(stateOf(rig) == RobotState::LineFollowing);  // 2000 ms - 1 us
    rig.clock.advance(1us);
    rig.controller.step();
    CHECK(stateOf(rig) == RobotState::LineFollowing);  // exactly 2000 ms: not yet expired
    CHECK(rig.leftDuty() > 0.0);
    rig.clock.advance(1us);
    rig.controller.step();
    CHECK(stateOf(rig) == RobotState::Idle);  // 2000 ms + 1 us: expired
    CHECK(rig.motorsStopped());
    CHECK(!rig.controller.status().controllingClient.has_value());
    // A later heartbeat from the expired client does not restart anything.
    rig.controller.noteClientActivity(5);
    rig.feedClearScan();
    rig.controller.step();
    CHECK(rig.motorsStopped());
    CHECK(rig.stbyNeverHigh());
}

TEST_CASE("p7 boundary: a heartbeat just before expiry extends the deadline by a full 2000 ms") {
    BoundaryRig rig;
    rig.scans(3);
    CHECK(rig.controller.start(5).ok);
    for (int i = 0; i < 19; ++i) {
        rig.clock.advance(100ms);
        rig.feedClearScan();
        rig.controller.step();
    }
    rig.clock.advance(100ms - 1us);
    rig.controller.noteClientActivity(5);  // at 2000 ms - 1 us
    for (int i = 0; i < 19; ++i) {
        rig.clock.advance(100ms);
        rig.feedClearScan();
        rig.controller.step();
    }
    rig.clock.advance(100ms);  // exactly 2000 ms after the heartbeat
    rig.feedClearScan();
    rig.controller.step();
    CHECK(stateOf(rig) == RobotState::LineFollowing);
    rig.clock.advance(1us);
    rig.controller.step();
    CHECK(stateOf(rig) == RobotState::Idle);
    CHECK(rig.motorsStopped());
}

// ── 3. Safety commands act even when the request is imperfect (F2) ─────────

namespace {

struct ProtoRig : ControllerRig {
    RobotCommandProtocol protocol{controller};
    Json send(const std::string& line, ConnectionId client = 1) { return Json::parse(protocol.onLine(client, line)); }
    Json sendRestricted(const std::string& line, ConnectionId client = 99) {
        return Json::parse(protocol.onRestrictedLine(client, line));
    }
};

}  // namespace

TEST_CASE("p7 F2: EMERGENCY_STOP with a stray field or a bad id still stops, with a warning") {
    {
        ProtoRig rig;
        moving(rig, 1);
        const Json r = rig.send(R"({"command":"EMERGENCY_STOP","reason":"button"})");
        CHECK(r.at("ok").asBool());
        CHECK(r.at("state").asString() == "EMERGENCY_STOP");
        CHECK(r.find("warning") != nullptr);
        CHECK(rig.motorsStopped());
    }
    {
        ProtoRig rig;
        moving(rig, 1);
        const Json r = rig.send(R"({"command":"EMERGENCY_STOP","id":{"bad":1}})");
        CHECK(r.at("ok").asBool());
        CHECK(r.find("id") == nullptr);  // an invalid id is never echoed
        CHECK(stateOf(rig) == RobotState::EmergencyStop);
        CHECK(rig.motorsStopped());
    }
    {
        ProtoRig rig;
        moving(rig, 1);
        const Json r = rig.send(R"({"command":"STOP","mode":"LINE_FOLLOW","id":7})");
        CHECK(r.at("ok").asBool());
        CHECK(r.at("id").asNumber() == 7.0);
        CHECK(stateOf(rig) == RobotState::Idle);
        CHECK(rig.motorsStopped());
    }
}

TEST_CASE("p7 F2: other commands stay strict; unparseable JSON is never acted on") {
    ProtoRig rig;
    rig.scans(3);
    CHECK(rig.send(R"({"command":"START","extra":1})").at("error").at("code").asString() == "INVALID_REQUEST");
    CHECK(stateOf(rig) == RobotState::Idle);
    moving(rig, 1);
    CHECK(rig.send("EMERGENCY_STOP").at("error").at("code").asString() == "INVALID_JSON");
    CHECK(stateOf(rig) == RobotState::LineFollowing);
}

TEST_CASE("p7 F2: an imperfect request is not a heartbeat") {
    BoundaryRig rig;
    RobotCommandProtocol protocol{rig.controller};
    rig.scans(3);
    CHECK(rig.controller.start(5).ok);
    for (int i = 0; i < 15; ++i) {
        rig.clock.advance(100ms);
        rig.feedClearScan();
        rig.controller.step();
    }
    // STATUS with a bad id: refused, and must not refresh client 5's activity
    (void)protocol.onLine(5, R"({"command":"STATUS","id":1.5})");
    for (int i = 0; i < 6; ++i) {
        rig.clock.advance(100ms);
        rig.feedClearScan();
        rig.controller.step();
    }
    CHECK(stateOf(rig) == RobotState::Idle);  // expired 2000 ms after START
    CHECK(rig.motorsStopped());
}

TEST_CASE("p7 F3: a restricted (over-limit) connection may stop the robot but not drive it") {
    ProtoRig rig;
    rig.scans(3);
    const Json refused = rig.sendRestricted(R"({"command":"START"})");
    CHECK(refused.at("error").at("code").asString() == "TOO_MANY_CLIENTS");
    CHECK(stateOf(rig) == RobotState::Idle);
    CHECK(rig.sendRestricted(R"({"command":"STATUS"})").at("error").at("code").asString() == "TOO_MANY_CLIENTS");
    CHECK(rig.sendRestricted("not json").at("error").at("code").asString() == "TOO_MANY_CLIENTS");
    moving(rig, 1);
    const Json r = rig.sendRestricted(R"({"command":"EMERGENCY_STOP"})");
    CHECK(r.at("ok").asBool());
    CHECK(r.find("warning") != nullptr);  // tells the client it is being closed
    CHECK(stateOf(rig) == RobotState::EmergencyStop);
    CHECK(rig.motorsStopped());
    CHECK(rig.stbyNeverHigh());
}

// ── 4. Seeded invariant check over random command / sensor sequences ───────

TEST_CASE("p7 invariants: 3000 seeded random operations never violate the safety rules") {
    ControllerRig rig;
    rig.gpio.setEventRecording(false);  // thousands of scans: do not keep every read
    rig.leftPwm.setHistoryRecording(false);
    rig.rightPwm.setHistoryRecording(false);

    std::uint64_t seed = 0x9E3779B97F4A7C15ull;
    auto next = [&](std::uint32_t n) {
        seed = seed * 6364136223846793005ull + 1442695040888963407ull;  // fixed LCG: same on every platform
        return static_cast<std::uint32_t>((seed >> 33) % n);
    };
    const ClientId clients[] = {kLocalClient, kLocalClient, 5, 6};
    const std::uint8_t masks[] = {0b00100, 0b01100, 0b00110, 0b10000, 0b00001, 0b00000, 0b11111, 0b10001};

    int violations = 0;
    int movingChecks = 0;
    int stopsWhileMoving = 0;
    const auto timeout = IClock::Duration(rig.controller.config().scanTimeout);

    for (int i = 0; i < 3000; ++i) {
        const RobotState before = stateOf(rig);
        const bool wasMoving = !rig.motorsStopped();
        // Weighted so that movement (3 clear scans, START, step) is common.
        const std::uint32_t roll = next(40);
        const ClientId c = clients[next(4)];
        bool movedByCommand = false;
        bool controlStep = false;
        bool stallCheck = false;
        if (roll < 14) {
            rig.setObstacles(100.0, 100.0);
            rig.controller.scanObstacles();
        } else if (roll < 16) {
            rig.setObstacles(next(2) == 0 ? 10.0 : 100.0, next(2) == 0 ? 10.0 : 100.0);
            rig.controller.scanObstacles();
        } else if (roll < 17) {
            rig.left(EchoScenario::noEcho());
            rig.controller.scanObstacles();
        } else if (roll < 19) {
            rig.setLine(masks[next(8)]);
        } else if (roll < 22) {
            movedByCommand = rig.controller.start(c).ok;
        } else if (roll < 24) {
            movedByCommand = rig.controller.resume(c).ok;
        } else if (roll < 25) {
            rig.controller.stop(c);
        } else if (roll < 26) {
            rig.controller.emergencyStop(c);
        } else if (roll < 28) {
            rig.controller.reset(c);
        } else if (roll < 36) {
            rig.clock.advance(20ms);
            rig.controller.step();
            controlStep = true;
        } else if (roll < 37) {
            rig.clock.advance(next(2) == 0 ? 300ms : 1100ms);  // provokes watchdog / heartbeat expiry
            rig.controller.step();
            controlStep = true;
        } else if (roll < 38) {
            rig.controller.clientDisconnected(c);
        } else if (roll < 39) {
            // Phase 7.1: the main loop stalls; only the supervisor runs.
            rig.clock.advance(250ms);
            rig.controller.superviseControlLoop(0ms);
            stallCheck = true;
        } else {
            rig.controller.noteClientActivity(c);
        }

        const ControllerStatus s = rig.controller.status();
        const bool duty = !rig.motorsStopped();
        bool ok = rig.stbyNeverHigh();
        // Non-zero PWM only while line following with permission. The scan
        // age gets 1 ms of slack because status() reads the clock after the
        // step that last checked it.
        if (duty) {
            ++movingChecks;
            ok = ok && s.state == RobotState::LineFollowing && s.safetyState == SafetyState::Clear &&
                 s.scanAge.has_value() && *s.scanAge <= timeout + IClock::Duration(1ms);
        }
        if (s.state != RobotState::LineFollowing) {
            ok = ok && !duty;
        }
        if (s.state == RobotState::EmergencyStop) {
            ok = ok && s.motorEmergencyStopLatched;
        }
        // LINE_FOLLOWING is entered only through a successful START/RESUME.
        if (s.state == RobotState::LineFollowing && before != RobotState::LineFollowing) {
            ok = ok && movedByCommand;
        }
        // Nothing but a control step can turn the motors on.
        if (duty && !wasMoving) {
            ok = ok && controlStep;
        }
        // A stalled loop never leaves the motors running.
        if (stallCheck) {
            ok = ok && !duty;
        }
        if (wasMoving && !duty) {
            ++stopsWhileMoving;
        }
        if (!ok) {
            ++violations;
        }
    }
    CHECK(violations == 0);
    CHECK(movingChecks > 50);       // the sequence really exercised movement...
    CHECK(stopsWhileMoving > 10);   // ...and stops from motion
    std::cout << "    (invariant run: " << movingChecks << " checks while moving, " << stopsWhileMoving
              << " stops from motion)" << std::endl;
}

#include "TestHarness.h"
#include "ControllerRig.h"

#include "payirbot/Json.h"
#include "payirbot/RobotCommandProtocol.h"

#include <chrono>
#include <string>

using namespace payirbot;
using namespace std::chrono_literals;
using testrig::ControllerRig;

namespace {

struct ProtocolRig : ControllerRig {
    RobotCommandProtocol protocol{controller};
    using ControllerRig::ControllerRig;

    Json send(const std::string& line, ConnectionId client = 1) {
        const std::string response = protocol.onLine(client, line);
        CHECK(response.find('\n') == std::string::npos);  // one line per response
        return Json::parse(response);
    }
};

std::string code(const Json& response) {
    const Json* error = response.find("error");
    return error != nullptr ? error->at("code").asString() : std::string();
}

}  // namespace

TEST_CASE("protocol: STATUS returns state, safety and motor summary, and echoes the id") {
    ProtocolRig rig;
    const Json r = rig.send(R"({"command":"STATUS","id":"abc"})");
    CHECK(r.at("ok").asBool());
    CHECK(r.at("id").asString() == "abc");
    CHECK(r.at("command").asString() == "STATUS");
    CHECK(r.at("state").asString() == "IDLE");
    const Json& s = r.at("status");
    CHECK(s.at("protocolVersion").asNumber() == 1.0);
    CHECK(s.at("movementPermitted").asBool() == false);
    CHECK(s.at("safety").at("state").asString() == "LOCKED");
    CHECK(s.at("safety").at("requiredClearScans").asNumber() == 3.0);
    CHECK(s.at("safety").at("scanAgeMs").isNull());
    CHECK(s.at("safety").at("obstacleThresholdCm").asNumber() == 25.0);
    CHECK(s.at("motors").at("powerLocked").asBool());
    CHECK(s.at("motors").at("leftSpeed").asNumber() == 0.0);
    CHECK(rig.send(R"({"command":"STATUS","id":42})").at("id").asNumber() == 42.0);
}

TEST_CASE("protocol: malformed messages are rejected with clear codes") {
    ProtocolRig rig;
    CHECK(code(rig.send("not json")) == "INVALID_JSON");
    CHECK(code(rig.send("{\"command\":")) == "INVALID_JSON");
    CHECK(code(rig.send(R"(["STATUS"])")) == "INVALID_REQUEST");
    CHECK(code(rig.send(R"("STATUS")")) == "INVALID_REQUEST");
    CHECK(code(rig.send(R"({})")) == "INVALID_REQUEST");
    CHECK(code(rig.send(R"({"command":5})")) == "INVALID_REQUEST");
    CHECK(code(rig.send(R"({"command":"status"})")) == "UNKNOWN_COMMAND");  // case-sensitive
    CHECK(code(rig.send(R"({"command":"FLY"})")) == "UNKNOWN_COMMAND");
    // (STOP / EMERGENCY_STOP with stray fields still act: see the Phase 7 tests)
    CHECK(code(rig.send(R"({"command":"RESUME","speed":1})")) == "INVALID_REQUEST");
    CHECK(code(rig.send(R"({"command":"STATUS","mode":"LINE_FOLLOW"})")) == "INVALID_REQUEST");
    CHECK(code(rig.send(R"({"command":"START","mode":"MANUAL"})")) == "INVALID_REQUEST");
    CHECK(code(rig.send(R"({"command":"START","mode":1})")) == "INVALID_REQUEST");
    CHECK(code(rig.send(R"({"command":"STATUS","id":{}})")) == "INVALID_REQUEST");
    CHECK(code(rig.send(R"({"command":"STATUS","id":1.5})")) == "INVALID_REQUEST");
    CHECK(code(rig.send(R"({"command":"STATUS","id":")" + std::string(65, 'x') + "\"}")) == "INVALID_REQUEST");
    CHECK(code(rig.send(R"({"command":"STATUS","command":"START"})")) == "INVALID_JSON");  // duplicate key
    // the id is echoed on errors when it was valid; state is always present
    const Json r = rig.send(R"({"command":"FLY","id":9})");
    CHECK(r.at("id").asNumber() == 9.0);
    CHECK(r.at("state").asString() == "IDLE");
    CHECK(!r.at("ok").asBool());
    // nothing moved
    CHECK(rig.controller.status().state == RobotState::Idle);
    CHECK(!rig.leftPwm.wasEverNonZero());
}

TEST_CASE("protocol: START is refused until three clear scans, then accepted") {
    ProtocolRig rig;
    Json r = rig.send(R"({"command":"START","mode":"LINE_FOLLOW","id":1})");
    CHECK(!r.at("ok").asBool());
    CHECK(code(r) == "NOT_PERMITTED");
    rig.scans(3);
    r = rig.send(R"({"command":"START","id":2})");
    CHECK(r.at("ok").asBool());
    CHECK(r.at("state").asString() == "LINE_FOLLOWING");
    rig.controller.step();
    CHECK(rig.leftDuty() > 0.0);
    r = rig.send(R"({"command":"STOP"})");
    CHECK(r.at("ok").asBool());
    CHECK(r.at("state").asString() == "IDLE");
    CHECK(rig.motorsStopped());
}

TEST_CASE("protocol: EMERGENCY_STOP latches; START refused; RESET returns to IDLE") {
    ProtocolRig rig;
    rig.scans(3);
    rig.send(R"({"command":"START"})");
    rig.controller.step();
    Json r = rig.send(R"({"command":"EMERGENCY_STOP"})");
    CHECK(r.at("ok").asBool());
    CHECK(r.at("state").asString() == "EMERGENCY_STOP");
    CHECK(rig.motorsStopped());
    CHECK(code(rig.send(R"({"command":"START"})")) == "EMERGENCY_STOP_ACTIVE");
    CHECK(code(rig.send(R"({"command":"RESUME"})")) == "EMERGENCY_STOP_ACTIVE");
    r = rig.send(R"({"command":"RESET"})");
    CHECK(r.at("ok").asBool());
    CHECK(r.at("state").asString() == "IDLE");
    CHECK(code(rig.send(R"({"command":"RESET"})")) == "INVALID_STATE");
}

TEST_CASE("protocol: RESUME after a safety stop") {
    ProtocolRig rig;
    rig.scans(3);
    rig.send(R"({"command":"START"})");
    rig.setObstacles(10.0, 100.0);
    rig.scans(1);
    CHECK(rig.send(R"({"command":"STATUS"})").at("state").asString() == "SAFETY_STOP");
    CHECK(code(rig.send(R"({"command":"RESUME"})")) == "NOT_PERMITTED");
    rig.setObstacles(100.0, 100.0);
    rig.scans(3);
    const Json r = rig.send(R"({"command":"RESUME"})");
    CHECK(r.at("ok").asBool());
    CHECK(r.at("state").asString() == "LINE_FOLLOWING");
}

TEST_CASE("protocol: DIAGNOSTICS reports both sensors, the line and recent events") {
    ProtocolRig rig;
    rig.setObstacles(12.0, 100.0);
    rig.scans(1);
    const Json r = rig.send(R"({"command":"DIAGNOSTICS"})");
    CHECK(r.at("ok").asBool());
    const Json& d = r.at("diagnostics");
    const Json& scan = d.at("lastScan");
    CHECK(scan.at("sequence").asNumber() == 1.0);
    CHECK(scan.at("left").at("state").asString() == "Obstacle");
    CHECK(scan.at("left").at("distanceCm").asNumber() > 11.9);
    CHECK(scan.at("right").at("state").asString() == "Clear");
    CHECK(d.at("line").isNull());  // not line following yet
    CHECK(d.at("status").at("safety").at("state").asString() == "OBSTACLE_DETECTED");
    bool sawObstacle = false;
    for (const Json& e : d.at("recentEvents").asArray()) {
        sawObstacle = sawObstacle || e.at("type").asString() == "OBSTACLE_DETECTED";
        CHECK(e.at("ageMs").asNumber() >= 0.0);
    }
    CHECK(sawObstacle);
    CHECK(d.at("safetyDetail").asString().find("left obstacle") != std::string::npos);
}

TEST_CASE("protocol: only valid requests count as heartbeats") {
    RobotControllerConfig config;
    config.clientTimeout = 300ms;
    ProtocolRig rig(config);
    rig.scans(3);
    CHECK(rig.send(R"({"command":"START"})", 5).at("ok").asBool());
    for (int i = 0; i < 4; ++i) {  // valid STATUS heartbeats between scans
        rig.scans(1);
        rig.send(R"({"command":"STATUS"})", 5);
        rig.controller.step();
    }
    CHECK(rig.controller.status().state == RobotState::LineFollowing);
    for (int i = 0; i < 4; ++i) {  // garbage only
        rig.scans(1);
        rig.send("garbage", 5);
        rig.send(R"({"command":"NOPE"})", 5);
        rig.controller.step();
    }
    CHECK(rig.controller.status().state == RobotState::Idle);
    CHECK(rig.motorsStopped());
}

TEST_CASE("protocol: disconnect of the controlling client stops the robot") {
    ProtocolRig rig;
    rig.scans(3);
    rig.send(R"({"command":"START"})", 3);
    rig.controller.step();
    CHECK(rig.leftDuty() > 0.0);
    rig.protocol.onDisconnect(3);
    CHECK(rig.motorsStopped());
    CHECK(rig.controller.status().state == RobotState::Idle);
}

TEST_CASE("protocol: transport errors are well-formed JSON") {
    ProtocolRig rig;
    const Json r = Json::parse(rig.protocol.transportError("MESSAGE_TOO_LARGE", "too big"));
    CHECK(!r.at("ok").asBool());
    CHECK(code(r) == "MESSAGE_TOO_LARGE");
    CHECK(r.at("error").at("message").asString() == "too big");
}

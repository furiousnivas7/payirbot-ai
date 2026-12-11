#include "payirbot/RobotCommandProtocol.h"

#include <chrono>
#include <cmath>
#include <optional>

namespace payirbot {

namespace {

using std::chrono::duration_cast;
using std::chrono::milliseconds;

constexpr std::size_t kMaxIdLength = 64;

Json ms(IClock::Duration d) {
    return Json(static_cast<long long>(duration_cast<milliseconds>(d).count()));
}

Json optionalNumber(const std::optional<double>& value) {
    return value ? Json(*value) : Json(nullptr);
}

Json sideToJson(const SideReport& side) {
    return Json::object({
        {"state", toString(side.state)},
        {"status", toString(side.measurement.status)},
        {"distanceCm", optionalNumber(side.measurement.distanceCm)},
        {"rawDistanceCm", optionalNumber(side.measurement.rawDistanceCm)},
        {"detail", side.measurement.detail},
    });
}

Json errorResponse(const Json* id, const std::string* command, const std::string& state, const std::string& code,
                   const std::string& message) {
    Json r = Json::object({{"ok", false}});
    if (id != nullptr) {
        r.set("id", *id);
    }
    if (command != nullptr) {
        r.set("command", *command);
    }
    if (!state.empty()) {
        r.set("state", state);
    }
    r.set("error", Json::object({{"code", code}, {"message", message}}));
    return r;
}

bool validId(const Json& id) {
    if (id.isString()) {
        return id.asString().size() <= kMaxIdLength;
    }
    if (id.isNumber()) {
        const double v = id.asNumber();
        return v == std::floor(v) && std::fabs(v) <= 9007199254740991.0;  // exact integer
    }
    return false;
}

}  // namespace

Json statusToJson(const ControllerStatus& s) {
    return Json::object({
        {"protocolVersion", kProtocolVersion},
        {"state", toString(s.state)},
        {"stateReason", s.stateReason},
        {"movementPermitted", s.movementPermitted},
        {"safety", Json::object({
                       {"state", toString(s.safetyState)},
                       {"consecutiveClearScans", s.consecutiveClearScans},
                       {"requiredClearScans", s.requiredClearScans},
                       {"obstacleLatched", s.obstacleLatched},
                       {"faultLatched", s.faultLatched},
                       {"scanFresh", s.scanFresh},
                       {"scanAgeMs", s.scanAge ? ms(*s.scanAge) : Json(nullptr)},
                       {"obstacleThresholdCm", s.obstacleThresholdCm},
                   })},
        {"motors", Json::object({
                       {"leftSpeed", s.leftTrackSpeed},
                       {"rightSpeed", s.rightTrackSpeed},
                       {"emergencyStopLatched", s.motorEmergencyStopLatched},
                       {"powerLocked", s.motorPowerLocked},
                   })},
        {"controllingClient", s.controllingClient ? Json(*s.controllingClient) : Json(nullptr)},
    });
}

Json diagnosticsToJson(const ControllerDiagnostics& d) {
    Json scan(nullptr);
    if (d.lastScan) {
        scan = Json::object({
            {"sequence", d.lastScan->sequence},
            {"overall", toString(d.lastScan->overall)},
            {"left", sideToJson(d.lastScan->left)},
            {"right", sideToJson(d.lastScan->right)},
        });
    }
    Json line(nullptr);
    if (d.lastLine) {
        const LineFollowResult& l = *d.lastLine;
        line = Json::object({
            {"status", toString(l.status)},
            {"ambiguity", toString(l.ambiguity)},
            {"pattern", static_cast<unsigned>(l.pattern)},
            {"activeCount", l.activeCount},
            {"position", l.position},
            {"error", l.error},
            {"leftSpeed", l.leftSpeed},
            {"rightSpeed", l.rightSpeed},
            {"searching", l.searching},
        });
    }
    Json::Array events;
    for (const ControllerEvent& e : d.recentEvents) {
        events.push_back(Json::object({{"ageMs", ms(d.takenAt - e.at)}, {"type", e.type}, {"detail", e.detail}}));
    }
    return Json::object({
        {"status", statusToJson(d.status)},
        {"lastScan", scan},
        {"line", line},
        {"safetyDetail", d.lastSafetyDetail},
        {"recentEvents", Json(std::move(events))},
    });
}

std::string RobotCommandProtocol::transportError(const std::string& code, const std::string& message) {
    return errorResponse(nullptr, nullptr, "", code, message).dump();
}

void RobotCommandProtocol::onDisconnect(ConnectionId client) {
    controller_.clientDisconnected(client);
}

std::string RobotCommandProtocol::onLine(ConnectionId client, const std::string& line) {
    return guardedHandle(client, line, false);
}

std::string RobotCommandProtocol::onRestrictedLine(ConnectionId client, const std::string& line) {
    return guardedHandle(client, line, true);
}

std::string RobotCommandProtocol::guardedHandle(ConnectionId client, const std::string& line, bool restricted) {
    try {
        return handle(client, line, restricted);
    } catch (const std::exception& e) {
        // Unexpected: fail safe (ERROR stops and latches the motors).
        controller_.reportExternalError(std::string("protocol: ") + e.what());
        return errorResponse(nullptr, nullptr, "ERROR", "INTERNAL_ERROR", std::string("request failed: ") + e.what())
            .dump();
    } catch (...) {
        controller_.reportExternalError("protocol: unknown error");
        return errorResponse(nullptr, nullptr, "ERROR", "INTERNAL_ERROR", "request failed").dump();
    }
}

std::string RobotCommandProtocol::handle(ConnectionId client, const std::string& line, bool restricted) {
    const std::string state = toString(controller_.status().state);
    Json request;
    try {
        request = Json::parse(line);
    } catch (const JsonError& e) {
        return errorResponse(nullptr, nullptr, state, restricted ? "TOO_MANY_CLIENTS" : "INVALID_JSON",
                             restricted ? std::string("too many clients; only EMERGENCY_STOP or STOP is accepted")
                                        : std::string(e.what()))
            .dump();
    }
    if (!request.isObject()) {
        return errorResponse(nullptr, nullptr, state, restricted ? "TOO_MANY_CLIENTS" : "INVALID_REQUEST",
                             restricted ? "too many clients; only EMERGENCY_STOP or STOP is accepted"
                                        : "request must be a JSON object")
            .dump();
    }

    const Json* commandField = request.find("command");
    const Json* rawId = request.find("id");
    const Json* id = (rawId != nullptr && validId(*rawId)) ? rawId : nullptr;
    const bool hasCommand = commandField != nullptr && commandField->isString();
    const std::string command = hasCommand ? commandField->asString() : std::string();
    // Safety commands act even when the rest of the request is imperfect:
    // a malformed id or a stray field must never block a stop.
    const bool safetyCommand = command == "EMERGENCY_STOP" || command == "STOP";

    if (restricted && !safetyCommand) {
        return errorResponse(id, hasCommand ? &command : nullptr, state, "TOO_MANY_CLIENTS",
                             "too many clients; only EMERGENCY_STOP or STOP is accepted on this connection")
            .dump();
    }

    // Validation: the first problem found, or "" for a valid request.
    std::string problemCode;
    std::string problem;
    if (rawId != nullptr && id == nullptr) {
        problemCode = "INVALID_REQUEST";
        problem = "\"id\" must be a string (max 64 chars) or an integer";
    } else if (!hasCommand) {
        problemCode = "INVALID_REQUEST";
        problem = "\"command\" (string) is required";
    }
    static const char* const kCommands[] = {"STATUS", "DIAGNOSTICS", "START", "STOP",
                                            "RESUME", "EMERGENCY_STOP", "RESET"};
    if (problem.empty()) {
        bool known = false;
        for (const char* c : kCommands) {
            known = known || command == c;
        }
        if (!known) {
            return errorResponse(id, &command, state, "UNKNOWN_COMMAND", "unknown command \"" + command + "\"")
                .dump();
        }
        for (const auto& member : request.asObject()) {
            const bool allowed = member.first == "command" || member.first == "id" ||
                                 (member.first == "mode" && command == "START");
            if (!allowed) {
                problemCode = "INVALID_REQUEST";
                problem = "unexpected field \"" + member.first + "\" for " + command;
                break;
            }
        }
    }
    if (problem.empty()) {
        if (const Json* mode = request.find("mode")) {
            if (!mode->isString() || mode->asString() != "LINE_FOLLOW") {
                problemCode = "INVALID_REQUEST";
                problem = "\"mode\" must be \"LINE_FOLLOW\" (the only mode available)";
            }
        }
    }
    if (!problem.empty() && !safetyCommand) {
        return errorResponse(rawId != nullptr ? id : nullptr, hasCommand ? &command : nullptr, state, problemCode,
                             problem)
            .dump();
    }

    // Only a fully valid request from a full connection is a heartbeat.
    if (problem.empty() && !restricted) {
        controller_.noteClientActivity(client);
    }

    CommandResult result;
    if (command == "STATUS" || command == "DIAGNOSTICS") {
        result.ok = true;
        result.message = "ok";
        result.state = controller_.status().state;
    } else if (command == "START") {
        result = controller_.start(client);
    } else if (command == "STOP") {
        result = controller_.stop(client);
    } else if (command == "RESUME") {
        result = controller_.resume(client);
    } else if (command == "EMERGENCY_STOP") {
        result = controller_.emergencyStop(client);
    } else {
        result = controller_.reset(client);
    }

    std::string warning = problem.empty() ? std::string() : command + " executed despite: " + problem;
    if (restricted) {
        warning += std::string(warning.empty() ? "" : "; ") +
                   "connection is over the client limit and is closed after this response";
    }

    if (!result.ok) {
        Json r = errorResponse(id, &command, toString(result.state), result.code, result.message);
        if (!warning.empty()) {
            r.set("warning", warning);
        }
        return r.dump();
    }
    Json response = Json::object({{"ok", true}});
    if (id != nullptr) {
        response.set("id", *id);
    }
    response.set("command", command);
    response.set("state", toString(result.state));
    response.set("message", result.message);
    if (!warning.empty()) {
        response.set("warning", warning);
    }
    if (command == "STATUS") {
        response.set("status", statusToJson(controller_.status()));
    } else if (command == "DIAGNOSTICS") {
        response.set("diagnostics", diagnosticsToJson(controller_.diagnostics()));
    }
    return response.dump();
}

}  // namespace payirbot

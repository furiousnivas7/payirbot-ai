#pragma once
// JSON command protocol between the Python application and the controller.
// Transport: one JSON object per line (see UnixSocketServer).
//
// Request:   {"command": "<NAME>", "id": <optional string or integer>, ...}
//   STATUS                               controller + safety + motor summary
//   DIAGNOSTICS                          STATUS plus last scan, last line
//                                        reading and recent events
//   START       optional "mode": "LINE_FOLLOW"  (the only mode in Phase 6)
//   STOP
//   RESUME
//   EMERGENCY_STOP
//   RESET                                clears EMERGENCY_STOP / ERROR to IDLE
// Unknown fields, wrong types and unknown commands are rejected, EXCEPT that
// EMERGENCY_STOP and STOP always act once "command" names them, even with an
// invalid id or an unexpected field: the response then carries "warning"
// (and is not a heartbeat). A connection over the client limit may send one
// EMERGENCY_STOP or STOP (anything else: TOO_MANY_CLIENTS) and is then closed.
// Unparseable JSON is never acted on.
//
// Response (always one line):
//   {"ok": true,  "id": ..., "command": "START", "state": "LINE_FOLLOWING",
//    "message": "...", ["status": {...}] ["diagnostics": {...}]}
//   {"ok": false, "id": ..., "command": "START", "state": "IDLE",
//    "error": {"code": "NOT_PERMITTED", "message": "..."}}
// "id" is echoed when the request carried a valid one; "command" when known.
//
// Error codes: INVALID_JSON, INVALID_REQUEST, UNKNOWN_COMMAND,
// MESSAGE_TOO_LARGE, TOO_MANY_CLIENTS (transport), NOT_PERMITTED,
// INVALID_STATE, EMERGENCY_STOP_ACTIVE, CONTROLLER_ERROR, SHUT_DOWN,
// INTERNAL_ERROR (an unexpected failure; the controller latches ERROR).
//
// Heartbeat: every VALID request from a client counts as activity. The
// client that started the robot must send something (e.g. STATUS) at least
// every clientTimeout, or the robot stops. Its disconnect also stops it.

#include "payirbot/Json.h"
#include "payirbot/RobotController.h"
#include "payirbot/UnixSocketServer.h"

#include <string>

namespace payirbot {

inline constexpr int kProtocolVersion = 1;

Json statusToJson(const ControllerStatus& status);
Json diagnosticsToJson(const ControllerDiagnostics& diagnostics);

class RobotCommandProtocol final : public IConnectionHandler {
public:
    explicit RobotCommandProtocol(RobotController& controller) : controller_(controller) {}

    std::string onLine(ConnectionId client, const std::string& line) override;
    void onDisconnect(ConnectionId client) override;
    std::string transportError(const std::string& code, const std::string& message) override;
    std::string onRestrictedLine(ConnectionId client, const std::string& line) override;

private:
    std::string guardedHandle(ConnectionId client, const std::string& line, bool restricted);
    std::string handle(ConnectionId client, const std::string& line, bool restricted);

    RobotController& controller_;
};

}  // namespace payirbot

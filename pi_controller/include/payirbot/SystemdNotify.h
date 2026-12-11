#pragma once
// Phase 9: systemd service-manager notifications (sd_notify protocol) without
// linking libsystemd.
//
// The protocol is a single datagram of "KEY=VALUE\n" lines sent to the
// AF_UNIX datagram socket named by $NOTIFY_SOCKET (a filesystem path, or an
// abstract name starting with '@' on Linux). This file uses only:
//   READY=1      the command socket is listening; systemd marks the unit started
//   STATUS=...   a one-line status shown by `systemctl status`
//   WATCHDOG=1   "still healthy" ping, needed at least every WatchdogSec
//   STOPPING=1   shutdown has begun
//
// Safety: sending never blocks (MSG_DONTWAIT) and never throws, so a stuck or
// missing service manager cannot delay a control step or an emergency stop.
// Without $NOTIFY_SOCKET (manual runs, the Mac, tests) nothing is sent.
//
// The watchdog is a backstop, not a guarantee: if the controller stops pinging,
// systemd kills and restarts it, and the new process starts in IDLE with STBY
// LOW. What the GPIO lines do between the kill and the restart depends on the
// real GPIO backend (not written yet) and on the STBY pull-down resistor.

#include <chrono>
#include <optional>
#include <string>

namespace payirbot {

struct SystemdNotifyConfig {
    std::string socketPath;                                // from $NOTIFY_SOCKET
    std::optional<std::chrono::microseconds> watchdogTimeout;  // from $WATCHDOG_USEC, for this process only
};

// Builds the config from the three environment values (nullptr = unset).
// Returns nullopt when NOTIFY_SOCKET is unset (not running under systemd).
// Throws std::invalid_argument for malformed values, so a misconfigured unit
// fails loudly at start-up instead of being killed later by the watchdog.
// A WATCHDOG_PID naming another process disables the watchdog for this one.
std::optional<SystemdNotifyConfig> systemdNotifyFromEnvironment(const char* notifySocket, const char* watchdogUsec,
                                                                const char* watchdogPid, long ownPid);

class SystemdNotifier {
public:
    explicit SystemdNotifier(std::string socketPath);
    ~SystemdNotifier();
    SystemdNotifier(const SystemdNotifier&) = delete;
    SystemdNotifier& operator=(const SystemdNotifier&) = delete;

    // Sends one datagram. Returns false (and remembers why) on any failure.
    bool send(const std::string& message) noexcept;
    const std::string& lastError() const { return lastError_; }

private:
    std::string path_;
    int fd_ = -1;
    std::string lastError_;
};

// Pure decision used by the runtime: ping the watchdog only while every
// worker thread has made progress within `limit`. Times are on one clock.
struct WatchdogHealth {
    bool healthy = false;
    std::string reason;  // empty when healthy
};
WatchdogHealth checkWatchdogHealth(std::chrono::nanoseconds now, std::chrono::nanoseconds supervisorBeat,
                                   std::chrono::nanoseconds scanBeat, std::chrono::nanoseconds limit);

}  // namespace payirbot

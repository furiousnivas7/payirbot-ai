// PayirBot Raspberry Pi controller entry point (Phase 6).
//
// Only the mock backend exists. Without `--backend mock` the program refuses
// to start, so it can never be mistaken for a real hardware controller. With
// the mock backend nothing is connected to the ultrasonic ECHO lines, so the
// sensors report faults and the safety lock keeps movement refused: START
// answers NOT_PERMITTED. That is the intended fail-safe behaviour.
//
//   payirbot_controller --backend mock                         run until Ctrl+C / SIGTERM
//   payirbot_controller --backend mock --run-seconds 2         stop by itself after 2 s
//   payirbot_controller --backend mock --socket /tmp/pb.sock   accept JSON commands
//
// Under systemd (Phase 9, deploy/payirbot-controller.service) the service
// manager sets NOTIFY_SOCKET and WATCHDOG_USEC; the controller then reports
// READY, sends watchdog pings while healthy, and reports STOPPING. Malformed
// values refuse start-up (exit 2) rather than risk watchdog kill loops.

#include "payirbot/ControllerRuntime.h"
#include "payirbot/MockGpioBackend.h"
#include "payirbot/MockPwmChannel.h"
#include "payirbot/SignalHandling.h"
#include "payirbot/SteadyClock.h"
#include "payirbot/SystemdNotify.h"

#include <chrono>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>
#include <unistd.h>

namespace {

constexpr int kUsageError = 2;

int usage(const char* message) {
    std::cerr << "error: " << message << "\n\n"
              << "usage: payirbot_controller --backend mock [--run-seconds N] [--socket PATH]\n"
              << "  Only the mock backend is available; no GPIO hardware is used.\n";
    return kUsageError;
}

}  // namespace

int main(int argc, char** argv) {
    std::string backendName;
    payirbot::RuntimeOptions options;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--backend" && i + 1 < argc) {
            backendName = argv[++i];
        } else if (arg == "--run-seconds" && i + 1 < argc) {
            char* end = nullptr;
            const long seconds = std::strtol(argv[++i], &end, 10);
            if (end == nullptr || *end != '\0' || seconds < 0) {
                return usage("--run-seconds needs a whole number >= 0");
            }
            options.maxRunTime = std::chrono::seconds(seconds);
        } else if (arg == "--socket" && i + 1 < argc) {
            payirbot::SocketServerConfig socket;
            socket.path = argv[++i];
            options.socket = socket;
        } else if (arg == "--help" || arg == "-h") {
            usage("help requested");
            return 0;
        } else {
            return usage(("unknown argument: " + arg).c_str());
        }
    }

    if (backendName.empty()) {
        return usage("--backend is required");
    }
    if (backendName != "mock") {
        return usage("only the 'mock' backend exists (no real GPIO backend yet)");
    }

    try {
        options.systemd = payirbot::systemdNotifyFromEnvironment(
            std::getenv("NOTIFY_SOCKET"), std::getenv("WATCHDOG_USEC"), std::getenv("WATCHDOG_PID"),
            static_cast<long>(::getpid()));
    } catch (const std::invalid_argument& error) {
        return usage((std::string("systemd environment: ") + error.what()).c_str());
    }

    // Mock only: the real IR polarity comes from calibration on the robot.
    options.lineSensors.polarity = payirbot::SensorPolarity::ActiveHigh;

    payirbot::installStopSignalHandlers();
    payirbot::MockGpioBackend backend;
    payirbot::MockPwmChannel leftPwm("PWMA");
    payirbot::MockPwmChannel rightPwm("PWMB");
    // Long-running process: do not keep a per-read/per-write log in memory.
    backend.setEventRecording(false);
    leftPwm.setHistoryRecording(false);
    rightPwm.setHistoryRecording(false);
    payirbot::SteadyClock clock;
    return payirbot::runRobotRuntime(backend, leftPwm, rightPwm, clock, payirbot::stopRequested(), options,
                                     std::cout);
}

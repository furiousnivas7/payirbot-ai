#include "payirbot/ControllerRuntime.h"

#include "payirbot/AsyncLineLog.h"
#include "payirbot/GPIOManager.h"
#include "payirbot/RobotCommandProtocol.h"
#include "payirbot/UltrasonicSensor.h"

#include <algorithm>
#include <exception>
#include <memory>
#include <thread>

namespace payirbot {

int runRobotRuntime(IGpioBackend& backend, IPwmChannel& leftPwm, IPwmChannel& rightPwm, IClock& clock,
                    const std::atomic<bool>& stop, const RuntimeOptions& options, std::ostream& rawOut) {
    // F6: nothing below writes to rawOut directly. `out` queues whole lines
    // (main thread only); other threads use asyncLog.append(). Declared
    // first, so it is destroyed last and flushes (at most ~1 s) on every exit.
    AsyncLineLog asyncLog(rawOut);
    std::ostream& out = asyncLog.stream();

    // Phase 9: systemd notifications (no-op unless running under systemd).
    std::optional<SystemdNotifier> notifier;
    if (options.systemd) {
        notifier.emplace(options.systemd->socketPath);
    }
    auto notify = [&](const std::string& message) {
        if (notifier && !notifier->send(message)) {
            out << "[systemd] notification failed: " << notifier->lastError() << '\n';
        }
    };

    std::optional<GPIOManager> gpio;
    try {
        gpio.emplace(backend, &out);
    } catch (const std::exception& error) {
        out << "GPIO initialisation failed: " << error.what() << '\n';
        notify(std::string("STATUS=GPIO initialisation failed: ") + error.what());
        return 1;
    }

    std::optional<TB6612MotorDriver> motors;
    std::optional<LineSensorArray> lineSensors;
    std::optional<UltrasonicSensor> leftUs;
    std::optional<UltrasonicSensor> rightUs;
    std::optional<RobotController> controller;
    std::optional<RobotCommandProtocol> protocol;
    std::unique_ptr<UnixSocketServer> server;
    try {
        motors.emplace(*gpio, leftPwm, rightPwm, options.motors);
        lineSensors.emplace(*gpio, options.lineSensors);
        leftUs.emplace(*gpio, clock, leftUltrasonicConfig());
        rightUs.emplace(*gpio, clock, rightUltrasonicConfig());
        controller.emplace(*motors, *lineSensors, *leftUs, *rightUs, clock, options.controller, &asyncLog);
        if (options.socket) {
            protocol.emplace(*controller);
            server = std::make_unique<UnixSocketServer>(*options.socket, *protocol);
        }
    } catch (const std::exception& error) {
        out << "Controller setup failed: " << error.what() << '\n';
        notify(std::string("STATUS=controller setup failed: ") + error.what());
        server.reset();
        controller.reset();
        if (motors) {
            motors->shutdown();
        }
        gpio->shutdown();
        return 4;
    }

    out << "PayirBot controller READY (backend=" << gpio->backendName() << ", state=IDLE, motor power "
        << (GPIOManager::kMotorPowerAllowed ? "allowed by build but not enabled" : "locked") << ", STBY LOW, socket="
        << (server ? server->path() : std::string("none")) << ")." << std::endl;

    // Phase 7: on ANY exit from here on (including an exception), stop and
    // join the helper threads before the objects they use are destroyed. A
    // joinable std::thread being destroyed would call std::terminate.
    struct ThreadGuard {
        std::atomic<bool>& stopFlag;
        std::thread& thread;
        ~ThreadGuard() {
            stopFlag.store(true);
            if (thread.joinable()) {
                thread.join();
            }
        }
    };
    // Progress stamps for the watchdog decision (clock.now() in nanoseconds).
    std::atomic<long long> supervisorBeat{clock.now().count()};
    std::atomic<long long> scanBeat{clock.now().count()};

    std::atomic<bool> superviseStop{false};
    std::thread supervisorThread;
    ThreadGuard superviseGuard{superviseStop, supervisorThread};
    std::atomic<bool> scanStop{false};
    std::thread scanThread;
    ThreadGuard scanGuard{scanStop, scanThread};

    // F7: independent of the main loop. Never touches the motors without the
    // controller lock; a busy lock is reported and retried next period.
    supervisorThread = std::thread([&] {
        while (!superviseStop.load()) {
            clock.sleepFor(options.supervisePeriod);
            const LoopCheck result = controller->superviseControlLoop(options.superviseLockWait);
            if (result == LoopCheck::LockBusy) {
                asyncLog.append("[runtime] loop supervisor: controller lock busy for " +
                                std::to_string(options.superviseLockWait.count()) + " ms; retrying");
            } else {
                supervisorBeat.store(clock.now().count());
            }
        }
    });

    scanThread = std::thread([&] {
        while (!scanStop.load()) {
            try {
                controller->scanObstacles();
                scanBeat.store(clock.now().count());
            } catch (const std::exception& e) {
                controller->reportExternalError(std::string("scan thread: ") + e.what());
                clock.sleepFor(std::chrono::milliseconds(100));
            } catch (...) {
                controller->reportExternalError("scan thread: unknown error");
                clock.sleepFor(std::chrono::milliseconds(100));
            }
        }
    });

    // READY only now: the command socket (if any) is listening and every
    // worker thread is running. The controller is IDLE with STBY LOW.
    notify("READY=1\nSTATUS=IDLE (motor power locked, STBY LOW, backend " + gpio->backendName() + ")");
    std::optional<IClock::Duration> pingInterval;
    IClock::Duration threadLimit = std::chrono::duration_cast<IClock::Duration>(options.watchdogThreadLimit);
    if (options.systemd && options.systemd->watchdogTimeout) {
        pingInterval = std::chrono::duration_cast<IClock::Duration>(*options.systemd->watchdogTimeout) / 2;
        threadLimit = std::min(threadLimit, *pingInterval);
        out << "[systemd] watchdog " << options.systemd->watchdogTimeout->count() / 1000 << " ms: ping every "
            << std::chrono::duration_cast<std::chrono::milliseconds>(*pingInterval).count()
            << " ms while all threads are healthy" << '\n';
    }
    IClock::Duration lastPing = clock.now();
    bool pingWithheld = false;

    const IClock::Duration started = clock.now();
    while (!stop.load()) {
        if (options.maxRunTime && clock.now() - started >= IClock::Duration(*options.maxRunTime)) {
            break;
        }
        try {
            if (server) {
                server->pollOnce(options.controlPeriod);
            } else {
                clock.sleepFor(options.controlPeriod);
            }
            controller->step();
            if (options.afterControlStep) {
                options.afterControlStep();
            }
            if (pingInterval) {
                const IClock::Duration now = clock.now();
                if (now - lastPing >= *pingInterval) {
                    const WatchdogHealth health =
                        checkWatchdogHealth(now, IClock::Duration(supervisorBeat.load()),
                                            IClock::Duration(scanBeat.load()), threadLimit);
                    if (health.healthy) {
                        notify("WATCHDOG=1");
                        lastPing = now;
                        if (pingWithheld) {
                            out << "[systemd] watchdog pings resumed" << '\n';
                            pingWithheld = false;
                        }
                    } else if (!pingWithheld) {
                        out << "[systemd] withholding watchdog ping: " << health.reason << '\n';
                        pingWithheld = true;
                    }
                }
            }
        } catch (const std::exception& e) {
            // Fail safe and keep running (so STATUS/RESET stay possible).
            controller->reportExternalError(std::string("control loop: ") + e.what());
            clock.sleepFor(options.controlPeriod);
        } catch (...) {
            controller->reportExternalError("control loop: unknown error");
            clock.sleepFor(options.controlPeriod);
        }
    }

    notify("STOPPING=1\nSTATUS=stopping: motors off, outputs LOW");
    // Stop the helper threads first; nothing here waits on the output (F6).
    scanStop.store(true);
    if (scanThread.joinable()) {
        scanThread.join();
    }
    superviseStop.store(true);
    if (supervisorThread.joinable()) {
        supervisorThread.join();
    }
    out << "Stopping: motors off, closing clients, driving all outputs LOW..." << '\n';
    server.reset();          // disconnects clients (stops the robot if one was driving)
    controller->shutdown();  // motors to the safe state
    motors->shutdown();
    gpio->shutdown();
    if (!gpio->shutdownErrors().empty()) {
        for (const auto& error : gpio->shutdownErrors()) {
            out << "  shutdown error: " << error << '\n';
        }
        return 3;
    }
    out << "Shutdown complete: all outputs LOW, STBY LOW, all lines released." << std::endl;
    return 0;
}

}  // namespace payirbot

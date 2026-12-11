#include "payirbot/ControllerLifecycle.h"

#include "payirbot/GPIOManager.h"

#include <exception>
#include <thread>

namespace payirbot {

int runController(IGpioBackend& backend, const std::atomic<bool>& stop,
                  const LifecycleOptions& options, std::ostream& out) {
    std::optional<GPIOManager> gpio;
    try {
        gpio.emplace(backend, &out);
    } catch (const std::exception& error) {
        out << "GPIO initialisation failed: " << error.what() << '\n';
        return 1;
    }

    out << "PayirBot controller READY (backend=" << gpio->backendName()
        << ", state=IDLE, motor power "
        << (GPIOManager::kMotorPowerAllowed ? "allowed by build but not enabled" : "locked")
        << ", STBY LOW). Waiting for stop signal..." << std::endl;

    const auto started = std::chrono::steady_clock::now();
    while (!stop.load()) {
        if (options.maxRunTime &&
            std::chrono::steady_clock::now() - started >= *options.maxRunTime) {
            break;
        }
        std::this_thread::sleep_for(options.pollInterval);
    }

    out << "Stopping: driving all outputs LOW..." << '\n';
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

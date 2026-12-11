#include "TestHarness.h"

#include "payirbot/ControllerLifecycle.h"
#include "payirbot/GPIOManager.h"
#include "payirbot/MockGpioBackend.h"
#include "payirbot/SignalHandling.h"

#include <atomic>
#include <csignal>
#include <sstream>

using namespace payirbot;

namespace {

bool contains(const std::string& text, const std::string& part) {
    return text.find(part) != std::string::npos;
}

}  // namespace

TEST_CASE("lifecycle: reports READY in IDLE and shuts down cleanly") {
    MockGpioBackend gpio;
    std::atomic<bool> stop{true};
    std::ostringstream out;

    const int code = runController(gpio, stop, LifecycleOptions{}, out);

    CHECK(code == 0);
    CHECK(contains(out.str(), "READY"));
    CHECK(contains(out.str(), "state=IDLE"));
    CHECK(contains(out.str(), "Shutdown complete"));
    CHECK(gpio.claimedCount() == 0);
    CHECK(!gpio.wasEverHigh(pinFor(PinRole::MotorStandby).bcm));
}

TEST_CASE("lifecycle: no output is ever driven HIGH during a run") {
    MockGpioBackend gpio;
    std::atomic<bool> stop{false};
    LifecycleOptions options;
    options.maxRunTime = std::chrono::milliseconds(120);
    options.pollInterval = std::chrono::milliseconds(10);
    std::ostringstream out;

    CHECK(runController(gpio, stop, options, out) == 0);
    for (const auto& pin : kPinMap) {
        CHECK(!gpio.wasEverHigh(pin.bcm));
    }
}

TEST_CASE("lifecycle: GPIO initialisation failure exits with code 1 and claims nothing") {
    MockGpioBackend gpio;
    gpio.markBusy(pinFor(PinRole::MotorPwmB).bcm);
    std::atomic<bool> stop{true};
    std::ostringstream out;

    CHECK(runController(gpio, stop, LifecycleOptions{}, out) == 1);
    CHECK(contains(out.str(), "GPIO initialisation failed"));
    CHECK(!contains(out.str(), "READY"));
    CHECK(gpio.claimedCount() == 0);
}

TEST_CASE("lifecycle: shutdown errors are reported with exit code 3") {
    MockGpioBackend gpio;
    gpio.failWriteOf(pinFor(PinRole::ServoSignal).bcm);
    std::atomic<bool> stop{true};
    std::ostringstream out;

    CHECK(runController(gpio, stop, LifecycleOptions{}, out) == 3);
    CHECK(contains(out.str(), "shutdown error"));
    CHECK(gpio.claimedCount() == 0);
    CHECK(gpio.levelOf(pinFor(PinRole::MotorStandby).bcm) == Level::Low);
}

TEST_CASE("signals: SIGINT and SIGTERM request a stop") {
    installStopSignalHandlers();

    clearStopRequestForTests();
    CHECK(!stopRequested().load());
    std::raise(SIGINT);
    CHECK(stopRequested().load());

    clearStopRequestForTests();
    std::raise(SIGTERM);
    CHECK(stopRequested().load());

    clearStopRequestForTests();
}

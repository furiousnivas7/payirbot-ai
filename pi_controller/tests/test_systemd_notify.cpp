// Phase 9: systemd notifications (READY / WATCHDOG / STOPPING) and the
// watchdog health rule. A fake notify socket stands in for systemd.
// Mock hardware only; STBY stays LOW throughout.

#include "TestHarness.h"
#include "ControllerRig.h"

#include "payirbot/ControllerRuntime.h"
#include "payirbot/MockGpioBackend.h"
#include "payirbot/MockPwmChannel.h"
#include "payirbot/SteadyClock.h"
#include "payirbot/SystemdNotify.h"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <sys/un.h>
#include <thread>
#include <unistd.h>
#include <utility>
#include <vector>

using namespace payirbot;
using namespace std::chrono_literals;

namespace {

using Steady = std::chrono::steady_clock;

// Stands in for systemd's notification socket.
class NotifyReceiver {
public:
    explicit NotifyReceiver(std::string watchPath = {}) : watchPath_(std::move(watchPath)) {
        char dirTemplate[] = "/tmp/pbnotifyXXXXXX";
        const char* dir = ::mkdtemp(dirTemplate);
        dir_ = dir != nullptr ? dir : "";
        path_ = dir_ + "/notify";
        fd_ = ::socket(AF_UNIX, SOCK_DGRAM, 0);
        sockaddr_un addr{};
        addr.sun_family = AF_UNIX;
        path_.copy(addr.sun_path, sizeof addr.sun_path - 1);
        ok_ = fd_ >= 0 && ::bind(fd_, reinterpret_cast<const sockaddr*>(&addr), sizeof addr) == 0;
        timeval tv{0, 50000};
        ::setsockopt(fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
        thread_ = std::thread([this] { loop(); });
    }
    ~NotifyReceiver() {
        stop_.store(true);
        thread_.join();
        ::close(fd_);
        ::unlink(path_.c_str());
        ::rmdir(dir_.c_str());
    }
    bool ok() const { return ok_; }
    const std::string& path() const { return path_; }

    struct Message {
        Steady::time_point at;
        std::string text;
        bool watchedPathExisted;  // was watchPath a socket when this arrived?
    };
    std::vector<Message> messages() {
        std::lock_guard<std::mutex> lock(mutex_);
        return messages_;
    }
    bool waitFor(const std::string& prefix, std::chrono::milliseconds limit) {
        std::unique_lock<std::mutex> lock(mutex_);
        return cv_.wait_for(lock, limit, [&] {
            for (const auto& m : messages_) {
                if (m.text.rfind(prefix, 0) == 0) {
                    return true;
                }
            }
            return false;
        });
    }

private:
    void loop() {
        char buf[512];
        while (!stop_.load()) {
            const ssize_t n = ::recv(fd_, buf, sizeof buf, 0);
            if (n <= 0) {
                continue;
            }
            bool existed = false;
            if (!watchPath_.empty()) {
                struct stat st {};
                existed = ::stat(watchPath_.c_str(), &st) == 0 && S_ISSOCK(st.st_mode);
            }
            std::lock_guard<std::mutex> lock(mutex_);
            messages_.push_back({Steady::now(), std::string(buf, static_cast<std::size_t>(n)), existed});
            cv_.notify_all();
        }
    }
    std::string watchPath_;
    std::string dir_;
    std::string path_;
    int fd_ = -1;
    bool ok_ = false;
    std::atomic<bool> stop_{false};
    std::thread thread_;
    std::mutex mutex_;
    std::condition_variable cv_;
    std::vector<Message> messages_;
};

std::vector<Steady::time_point> pingTimes(const std::vector<NotifyReceiver::Message>& messages) {
    std::vector<Steady::time_point> out;
    for (const auto& m : messages) {
        if (m.text == "WATCHDOG=1") {
            out.push_back(m.at);
        }
    }
    return out;
}

long maxGapMs(const std::vector<Steady::time_point>& times) {
    long gap = 0;
    for (std::size_t i = 1; i < times.size(); ++i) {
        gap = std::max(gap, static_cast<long>(
                                std::chrono::duration_cast<std::chrono::milliseconds>(times[i] - times[i - 1]).count()));
    }
    return gap;
}

// SteadyClock whose sleeps of exactly `target` can be frozen: the runtime's
// supervisor thread is the only caller sleeping for supervisePeriod.
class FreezableClock : public IClock {
public:
    explicit FreezableClock(Duration target) : target_(target) {}
    Duration now() override { return inner_.now(); }
    void sleepFor(Duration d) override {
        if (d == target_) {
            std::unique_lock<std::mutex> lock(mutex_);
            cv_.wait(lock, [&] { return !frozen_; });
        }
        inner_.sleepFor(d);
    }
    void freeze(bool on) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            frozen_ = on;
        }
        cv_.notify_all();
    }

private:
    SteadyClock inner_;
    Duration target_;
    std::mutex mutex_;
    std::condition_variable cv_;
    bool frozen_ = false;
};

struct RuntimeRig {
    MockGpioBackend backend;
    MockPwmChannel leftPwm{"PWMA"};
    MockPwmChannel rightPwm{"PWMB"};
    RuntimeOptions options;
    std::ostringstream out;
    RuntimeRig() {
        backend.setEventRecording(false);
        leftPwm.setHistoryRecording(false);
        rightPwm.setHistoryRecording(false);
        options.lineSensors.polarity = SensorPolarity::ActiveHigh;
        options.maxRunTime = std::chrono::seconds(30);  // backstop only
    }
    bool safeAfterShutdown() {
        return leftPwm.dutyCycle() == 0.0 && rightPwm.dutyCycle() == 0.0 && backend.claimedCount() == 0 &&
               !backend.wasEverHigh(testrig::bcm(PinRole::MotorStandby));
    }
};

}  // namespace

// ── Environment parsing ──────────────────────────────────────────────────

TEST_CASE("p9 systemd env: no NOTIFY_SOCKET means not under systemd") {
    CHECK(!systemdNotifyFromEnvironment(nullptr, "2000000", nullptr, 42).has_value());
}

TEST_CASE("p9 systemd env: notify socket without a watchdog") {
    const auto c = systemdNotifyFromEnvironment("/run/systemd/notify", nullptr, nullptr, 42);
    CHECK(c.has_value() && c->socketPath == "/run/systemd/notify" && !c->watchdogTimeout.has_value());
    const auto abstractName = systemdNotifyFromEnvironment("@/org/freedesktop/systemd1/notify", nullptr, nullptr, 42);
    CHECK(abstractName.has_value());
}

TEST_CASE("p9 systemd env: watchdog for this pid, any pid, or another pid") {
    const auto mine = systemdNotifyFromEnvironment("/run/systemd/notify", "2000000", "42", 42);
    CHECK(mine.has_value() && mine->watchdogTimeout == std::chrono::microseconds(2000000));
    const auto noPid = systemdNotifyFromEnvironment("/run/systemd/notify", "2000000", nullptr, 42);
    CHECK(noPid.has_value() && noPid->watchdogTimeout.has_value());
    const auto other = systemdNotifyFromEnvironment("/run/systemd/notify", "2000000", "43", 42);
    CHECK(other.has_value() && !other->watchdogTimeout.has_value());
}

TEST_CASE("p9 systemd env: malformed values are refused") {
    CHECK_THROWS_AS(systemdNotifyFromEnvironment("", nullptr, nullptr, 1), std::invalid_argument);
    CHECK_THROWS_AS(systemdNotifyFromEnvironment("relative/notify", nullptr, nullptr, 1), std::invalid_argument);
    CHECK_THROWS_AS(systemdNotifyFromEnvironment(("/" + std::string(200, 'x')).c_str(), nullptr, nullptr, 1),
                    std::invalid_argument);
    for (const char* bad : {"", "abc", "0", "-5", "12x", "99999999999999999999999"}) {
        CHECK_THROWS_AS(systemdNotifyFromEnvironment("/run/systemd/notify", bad, nullptr, 1), std::invalid_argument);
    }
    CHECK_THROWS_AS(systemdNotifyFromEnvironment("/run/systemd/notify", "2000000", "pid", 1), std::invalid_argument);
}

// ── Sender ───────────────────────────────────────────────────────────────

TEST_CASE("p9 notifier: sends one datagram per message") {
    NotifyReceiver receiver;
    CHECK(receiver.ok());
    SystemdNotifier notifier(receiver.path());
    CHECK(notifier.send("READY=1\nSTATUS=test"));
    CHECK(receiver.waitFor("READY=1", 1000ms));
    const auto messages = receiver.messages();
    CHECK(messages.size() == 1 && messages[0].text == "READY=1\nSTATUS=test");
}

TEST_CASE("p9 notifier: a missing service manager fails fast and never throws") {
    SystemdNotifier notifier("/tmp/payirbot-no-such-notify-socket");
    const auto t0 = Steady::now();
    bool sent = true;
    for (int i = 0; i < 50; ++i) {
        sent = sent && notifier.send("WATCHDOG=1");
    }
    CHECK(!sent);
    CHECK(!notifier.lastError().empty());
    CHECK(Steady::now() - t0 < 500ms);
}

// ── Health rule ──────────────────────────────────────────────────────────

TEST_CASE("p9 watchdog health: boundaries and reasons") {
    const std::chrono::nanoseconds limit = 1000ms;
    const std::chrono::nanoseconds now = 10s;
    CHECK(checkWatchdogHealth(now, now, now, limit).healthy);
    CHECK(checkWatchdogHealth(now, now - limit, now - limit, limit).healthy);  // exactly at the limit
    const auto sup = checkWatchdogHealth(now, now - limit - 1ns, now, limit);
    CHECK(!sup.healthy && sup.reason.find("supervisor") != std::string::npos);
    const auto scan = checkWatchdogHealth(now, now, now - limit - 1ns, limit);
    CHECK(!scan.healthy && scan.reason.find("scan") != std::string::npos);
}

// ── Runtime integration ──────────────────────────────────────────────────

TEST_CASE("p9 runtime: READY after the socket listens, pings while healthy, STOPPING last") {
    char dirTemplate[] = "/tmp/pbsdXXXXXX";
    const char* dir = ::mkdtemp(dirTemplate);
    CHECK(dir != nullptr);
    const std::string sockPath = std::string(dir != nullptr ? dir : "/tmp") + "/c.sock";
    NotifyReceiver receiver(sockPath);
    CHECK(receiver.ok());

    RuntimeRig rig;
    SocketServerConfig sc;
    sc.path = sockPath;
    rig.options.socket = sc;
    rig.options.systemd = SystemdNotifyConfig{receiver.path(), std::chrono::microseconds(400000)};
    SteadyClock clock;
    std::atomic<bool> stop{false};
    int rc = -1;
    std::thread runtime(
        [&] { rc = runRobotRuntime(rig.backend, rig.leftPwm, rig.rightPwm, clock, stop, rig.options, rig.out); });
    CHECK(receiver.waitFor("READY=1", 3000ms));
    std::this_thread::sleep_for(1300ms);
    stop.store(true);
    runtime.join();
    ::rmdir(dir != nullptr ? dir : "/nonexistent");

    const auto messages = receiver.messages();
    CHECK(!messages.empty() && messages.front().text.rfind("READY=1\nSTATUS=IDLE", 0) == 0);
    CHECK(!messages.empty() && messages.front().watchedPathExisted);  // socket was listening first
    CHECK(!messages.empty() && messages.back().text.rfind("STOPPING=1", 0) == 0);
    const auto pings = pingTimes(messages);
    CHECK(pings.size() >= 4);           // one every ~200 ms for ~1.3 s
    CHECK(maxGapMs(pings) < 400);       // always inside the watchdog period
    CHECK(rc == 0);
    CHECK(rig.safeAfterShutdown());
}

TEST_CASE("p9 runtime: no pings while the main loop is frozen") {
    NotifyReceiver receiver;
    RuntimeRig rig;
    rig.options.systemd = SystemdNotifyConfig{receiver.path(), std::chrono::microseconds(400000)};
    std::atomic<bool> stallNow{false};
    rig.options.afterControlStep = [&] {
        if (stallNow.exchange(false)) {
            std::this_thread::sleep_for(900ms);
        }
    };
    SteadyClock clock;
    std::atomic<bool> stop{false};
    int rc = -1;
    std::thread runtime(
        [&] { rc = runRobotRuntime(rig.backend, rig.leftPwm, rig.rightPwm, clock, stop, rig.options, rig.out); });
    CHECK(receiver.waitFor("READY=1", 3000ms));
    std::this_thread::sleep_for(500ms);
    stallNow.store(true);
    std::this_thread::sleep_for(1500ms);
    stop.store(true);
    runtime.join();

    const auto pings = pingTimes(receiver.messages());
    CHECK(maxGapMs(pings) >= 850);  // the 900 ms freeze produced no ping (systemd would act at 400 ms)
    CHECK(pings.size() >= 4);       // pings before and after the freeze
    CHECK(rc == 0);
    CHECK(rig.safeAfterShutdown());
}

TEST_CASE("p9 runtime: pings are withheld while the supervisor thread is frozen") {
    NotifyReceiver receiver;
    RuntimeRig rig;
    rig.options.systemd = SystemdNotifyConfig{receiver.path(), std::chrono::microseconds(400000)};
    rig.options.supervisePeriod = 17ms;  // the only sleep of exactly 17 ms
    FreezableClock clock(std::chrono::milliseconds(17));
    std::atomic<bool> stop{false};
    int rc = -1;
    std::thread runtime(
        [&] { rc = runRobotRuntime(rig.backend, rig.leftPwm, rig.rightPwm, clock, stop, rig.options, rig.out); });
    CHECK(receiver.waitFor("READY=1", 3000ms));
    std::this_thread::sleep_for(500ms);
    const std::size_t before = pingTimes(receiver.messages()).size();
    clock.freeze(true);
    std::this_thread::sleep_for(300ms);  // > limit (200 ms): the supervisor counts as stalled
    const std::size_t atFreeze = pingTimes(receiver.messages()).size();
    std::this_thread::sleep_for(800ms);
    const std::size_t duringFreeze = pingTimes(receiver.messages()).size();
    clock.freeze(false);
    std::this_thread::sleep_for(600ms);
    const std::size_t afterThaw = pingTimes(receiver.messages()).size();
    stop.store(true);
    runtime.join();

    CHECK(before >= 1);
    CHECK(duringFreeze == atFreeze);   // the main loop kept running, yet no ping was sent
    CHECK(afterThaw > duringFreeze);   // pings resume once the supervisor runs again
    const std::string log = rig.out.str();
    CHECK(log.find("withholding watchdog ping: loop supervisor thread silent") != std::string::npos);
    CHECK(log.find("watchdog pings resumed") != std::string::npos);
    CHECK(rc == 0);
    CHECK(rig.safeAfterShutdown());
}

TEST_CASE("p9 runtime: without systemd nothing is sent and behaviour is unchanged") {
    RuntimeRig rig;
    rig.options.maxRunTime = 200ms;
    SteadyClock clock;
    std::atomic<bool> stop{false};
    const int rc = runRobotRuntime(rig.backend, rig.leftPwm, rig.rightPwm, clock, stop, rig.options, rig.out);
    CHECK(rc == 0);
    CHECK(rig.out.str().find("[systemd]") == std::string::npos);
    CHECK(rig.safeAfterShutdown());
}

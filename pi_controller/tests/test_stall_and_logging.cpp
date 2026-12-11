// Phase 7.1: F6 (logging must never delay safety handling) and F7 (an
// independent supervisor stops the motors if the control loop stalls).
// Mock hardware only; STBY stays LOW throughout.

#include "TestHarness.h"
#include "ControllerRig.h"

#include "payirbot/AsyncLineLog.h"
#include "payirbot/ControllerRuntime.h"
#include "payirbot/Json.h"
#include "payirbot/MockGpioBackend.h"
#include "payirbot/MockPwmChannel.h"
#include "payirbot/SteadyClock.h"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <cstring>
#include <future>
#include <map>
#include <mutex>
#include <ostream>
#include <sstream>
#include <streambuf>
#include <string>
#include <sys/socket.h>
#include <sys/time.h>
#include <sys/un.h>
#include <thread>
#include <unistd.h>

using namespace payirbot;
using namespace std::chrono_literals;
using testrig::ControllerRig;

namespace {

// An output that can be "paused": while closed, every write blocks (like a
// terminal stopped with Ctrl+S or a full pipe).
struct Gate {
    std::mutex m;
    std::condition_variable cv;
    bool open = true;
    int blockedWriters = 0;
    std::string written;

    void close() {
        const std::lock_guard<std::mutex> lock(m);
        open = false;
    }
    void reopen() {
        const std::lock_guard<std::mutex> lock(m);
        open = true;
        cv.notify_all();
    }
    bool waitUntilBlocked(std::chrono::milliseconds limit) {
        std::unique_lock<std::mutex> lock(m);
        return cv.wait_for(lock, limit, [&] { return blockedWriters > 0; });
    }
    void pass(const char* s, std::size_t n) {
        std::unique_lock<std::mutex> lock(m);
        if (!open) {
            ++blockedWriters;
            cv.notify_all();
            cv.wait(lock, [&] { return open; });
            --blockedWriters;
        }
        written.append(s, n);
    }
    std::string text() {
        const std::lock_guard<std::mutex> lock(m);
        return written;
    }
};

struct GateBuf final : std::streambuf {
    explicit GateBuf(Gate& g) : gate(g) {}
    Gate& gate;

protected:
    int_type overflow(int_type ch) override {
        if (!traits_type::eq_int_type(ch, traits_type::eof())) {
            const char c = traits_type::to_char_type(ch);
            gate.pass(&c, 1);
        }
        return traits_type::not_eof(ch);
    }
    std::streamsize xsputn(const char* s, std::streamsize n) override {
        gate.pass(s, static_cast<std::size_t>(n));
        return n;
    }
};

struct GateStream {
    Gate gate;
    GateBuf buf{gate};
    std::ostream os{&buf};
};

// Deliberately breaks the ILineLog "never block" contract: models code that
// stalls while holding the controller lock.
struct BlockingSink final : ILineLog {
    std::mutex m;
    std::condition_variable cv;
    bool armed = false;
    bool entered = false;
    bool released = false;
    void append(std::string) noexcept override {
        std::unique_lock<std::mutex> lock(m);
        if (!armed) {
            return;
        }
        entered = true;
        cv.notify_all();
        cv.wait(lock, [&] { return released; });
    }
    void arm() {
        const std::lock_guard<std::mutex> lock(m);
        armed = true;
    }
    bool waitEntered(std::chrono::milliseconds limit) {
        std::unique_lock<std::mutex> lock(m);
        return cv.wait_for(lock, limit, [&] { return entered; });
    }
    void release() {
        const std::lock_guard<std::mutex> lock(m);
        released = true;
        cv.notify_all();
    }
};

// Runs fn on a helper thread. If it has not finished within `limit`, calls
// unblock() (so a regression fails the test instead of hanging it) and
// returns false.
template <typename Fn, typename Unblock>
bool completesWithin(std::chrono::milliseconds limit, Fn fn, Unblock unblock) {
    std::promise<void> done;
    auto finished = done.get_future();
    std::thread worker([&] {
        fn();
        done.set_value();
    });
    const bool ok = finished.wait_for(limit) == std::future_status::ready;
    if (!ok) {
        unblock();
    }
    worker.join();
    return ok;
}

struct FrozenClock : testrig::ClockAdapter {
    Duration now() override { return inner->peekNow(); }
    void sleepFor(Duration d) override { inner->sleepFor(d); }
};

struct AsyncHolder {
    GateStream out;
    AsyncLineLog log{out.os};
};
// Controller logging through an AsyncLineLog whose output can be paused.
// The gate must be open again before the rig is destroyed.
struct AsyncRig : AsyncHolder, ControllerRig {
    AsyncRig() : ControllerRig({}, nullptr, &log) {}
};

struct SinkHolder {
    BlockingSink sink;
};
struct SinkRig : SinkHolder, ControllerRig {
    SinkRig() : ControllerRig({}, nullptr, &sink) {}
};

struct FrozenHolder {
    FrozenClock frozen;
};
struct StallRig : FrozenHolder, ControllerRig {
    StallRig() : ControllerRig({}, &frozen) {}
};

RobotState stateOf(const ControllerRig& rig) {
    return rig.controller.status().state;
}

}  // namespace

// ── F6: AsyncLineLog ───────────────────────────────────────────────────────

TEST_CASE("p7.1 log: lines are written in order; stream() splits on newlines") {
    std::ostringstream out;
    {
        AsyncLineLog log(out);
        log.append("one");
        log.stream() << "two " << 2 << '\n' << "three" << std::endl;
        log.stream() << "partial";  // no newline: never emitted
        CHECK(log.stop());
    }
    CHECK(out.str() == "one\ntwo 2\nthree\n");
}

TEST_CASE("p7.1 log: append never waits for a blocked output; overflow is dropped and reported") {
    GateStream g;
    AsyncLineLog log(g.os, 8);
    g.gate.close();
    CHECK(completesWithin(1000ms, [&] { log.append("first"); }, [&] { g.gate.reopen(); }));
    CHECK(g.gate.waitUntilBlocked(2000ms));  // the writer took "first" and blocks on the output
    CHECK(completesWithin(
        1000ms,
        [&] {
            for (int i = 0; i < 18; ++i) {
                log.append("line " + std::to_string(i));  // 8 fit in the queue, 10 are dropped
            }
        },
        [&] { g.gate.reopen(); }));  // did not wait for the output
    CHECK(log.droppedTotal() == 10);
    g.gate.reopen();
    CHECK(log.stop());
    const std::string text = g.gate.text();
    CHECK(text.find("first\n") == 0);
    CHECK(text.find("line 7\n") != std::string::npos);
    CHECK(text.find("line 8\n") == std::string::npos);
    CHECK(text.find("[log] 10 line(s) dropped") != std::string::npos);
}

TEST_CASE("p7.1 log: stop() gives up on a permanently blocked output instead of hanging") {
    static GateStream g;  // the detached writer may still use it: keep it for the whole run
    auto* log = new AsyncLineLog(g.os);
    g.gate.close();
    CHECK(completesWithin(1000ms, [&] { log->append("stuck"); }, [&] { g.gate.reopen(); }));
    CHECK(g.gate.waitUntilBlocked(2000ms));
    bool stopResult = true;
    CHECK(completesWithin(1000ms, [&] { stopResult = log->stop(100ms); }, [&] { g.gate.reopen(); }));
    CHECK(!stopResult);
    delete log;  // safe: the detached writer owns its own state
    g.gate.reopen();
}

// ── F6: safety handling never waits for the log output ─────────────────────

TEST_CASE("p7.1 F6: EMERGENCY_STOP, control steps and status work while the log output is blocked") {
    AsyncRig rig;
    rig.startFollowing();
    rig.controller.step();
    CHECK(rig.leftDuty() > 0.0);
    rig.out.gate.close();
    // The writer takes "filler" and blocks on the paused output.
    CHECK(completesWithin(1000ms, [&] { rig.log.append("filler"); }, [&] { rig.out.gate.reopen(); }));
    CHECK(rig.out.gate.waitUntilBlocked(2000ms));
    rig.scans(2);              // the controller keeps working...
    rig.controller.step();
    CHECK(rig.leftDuty() > 0.0);

    // Run the stop in another thread with a deadline, so a regression fails
    // the test instead of hanging it.
    std::promise<CommandResult> done;
    auto result = done.get_future();
    std::thread stopper([&] { done.set_value(rig.controller.emergencyStop()); });
    const bool finished = result.wait_for(2000ms) == std::future_status::ready;
    CHECK(finished);
    if (!finished) {
        rig.out.gate.reopen();  // unblock the regression so the test can end
    }
    stopper.join();
    CHECK(result.get().ok);
    CHECK(rig.motorsStopped());
    CHECK(stateOf(rig) == RobotState::EmergencyStop);
    rig.controller.step();                       // the control loop is not stuck either
    CHECK(rig.controller.reset().ok);
    CHECK(stateOf(rig) == RobotState::Idle);
    rig.out.gate.reopen();
    CHECK(rig.log.stop());
    CHECK(rig.out.gate.text().find("EMERGENCY_STOP") != std::string::npos);  // logged once output resumed
    CHECK(rig.stbyNeverHigh());
}

TEST_CASE("p7.1 F6: the runtime shuts down safely while its output is blocked") {
    static GateStream g;  // the runtime's log writer may outlive the call
    g.gate.close();
    MockGpioBackend backend;
    backend.setEventRecording(false);
    MockPwmChannel leftPwm("PWMA");
    MockPwmChannel rightPwm("PWMB");
    SteadyClock clock;
    RuntimeOptions options;
    options.lineSensors.polarity = SensorPolarity::ActiveHigh;
    options.maxRunTime = std::chrono::seconds(1);  // no socket: stops by itself
    std::atomic<bool> stop{false};
    int rc = -1;
    const auto t0 = std::chrono::steady_clock::now();
    // ~1 s run + at most ~1 s waiting for the log. On a regression the
    // deadline reopens the output, so the test fails instead of hanging.
    CHECK(completesWithin(
        8000ms, [&] { rc = runRobotRuntime(backend, leftPwm, rightPwm, clock, stop, options, g.os); },
        [&] { g.gate.reopen(); }));
    const auto took = std::chrono::steady_clock::now() - t0;
    CHECK(rc == 0);
    CHECK(took < 5s);
    CHECK(backend.claimedCount() == 0);  // GPIO released although no line could be written
    CHECK(!backend.wasEverHigh(testrig::bcm(PinRole::MotorStandby)));
    CHECK(!leftPwm.wasEverNonZero() && !rightPwm.wasEverNonZero());
    g.gate.reopen();
}

// ── F7: control-loop supervisor ─────────────────────────────────────────────

TEST_CASE("p7.1 F7: stall boundary: nothing at exactly 200 ms, motors stopped at 200 ms + 1 us") {
    StallRig rig;
    rig.scans(3);
    CHECK(rig.controller.start().ok);
    rig.controller.step();
    CHECK(rig.leftDuty() > 0.0);
    rig.clock.advance(200ms);
    CHECK(rig.controller.superviseControlLoop(0ms) == LoopCheck::Healthy);
    CHECK(stateOf(rig) == RobotState::LineFollowing);
    CHECK(rig.leftDuty() > 0.0);
    rig.clock.advance(1us);
    CHECK(rig.controller.superviseControlLoop(0ms) == LoopCheck::StallStopped);
    CHECK(stateOf(rig) == RobotState::SafetyStop);
    CHECK(rig.motorsStopped());
    CHECK(rig.hasEvent("CONTROL_LOOP_STALL"));
    // The loop comes back: it does not restart anything by itself.
    rig.controller.step();
    CHECK(stateOf(rig) == RobotState::SafetyStop);
    CHECK(rig.motorsStopped());
    CHECK(rig.controller.superviseControlLoop(0ms) == LoopCheck::Healthy);  // already stopped: no repeat
    CHECK(rig.controller.resume().ok);
    rig.controller.step();
    CHECK(rig.leftDuty() > 0.0);
    CHECK(rig.stbyNeverHigh());
}

TEST_CASE("p7.1 F7: a quiet loop is harmless when not moving; START restarts the deadline") {
    StallRig rig;
    rig.clock.advance(10s);  // no step() at all
    CHECK(rig.controller.superviseControlLoop(0ms) == LoopCheck::Healthy);
    CHECK(!rig.hasEvent("CONTROL_LOOP_STALL"));
    rig.scans(3);
    CHECK(rig.controller.start().ok);  // long after the last step()
    CHECK(rig.controller.superviseControlLoop(0ms) == LoopCheck::Healthy);
    CHECK(stateOf(rig) == RobotState::LineFollowing);
    rig.clock.advance(200ms + 1us);  // ...but it is still enforced from START
    CHECK(rig.controller.superviseControlLoop(0ms) == LoopCheck::StallStopped);
    CHECK(stateOf(rig) == RobotState::SafetyStop);
    CHECK(!rig.leftPwm.wasEverNonZero());
}

TEST_CASE("p7.1 F7: EMERGENCY_STOP and ERROR stay latched; the supervisor does not touch them") {
    StallRig rig;
    rig.scans(3);
    rig.controller.start();
    rig.controller.step();
    rig.controller.emergencyStop();
    rig.clock.advance(1s);
    CHECK(rig.controller.superviseControlLoop(0ms) == LoopCheck::Healthy);
    CHECK(stateOf(rig) == RobotState::EmergencyStop);
    CHECK(rig.motorsStopped());
}

TEST_CASE("p7.1 F7: with the controller lock held elsewhere the supervisor reports LockBusy and waits") {
    SinkRig rig;
    rig.startFollowing();
    rig.controller.step();
    CHECK(rig.leftDuty() > 0.0);
    rig.sink.arm();
    std::thread holder([&] { rig.controller.stop(); });  // blocks inside its log line, lock held
    CHECK(rig.sink.waitEntered(2000ms));
    const auto t0 = std::chrono::steady_clock::now();
    LoopCheck result = LoopCheck::Healthy;
    std::chrono::steady_clock::duration waited{};
    CHECK(completesWithin(
        2000ms,
        [&] {
            result = rig.controller.superviseControlLoop(50ms);
            waited = std::chrono::steady_clock::now() - t0;
        },
        [&] { rig.sink.release(); }));  // bounded wait, not forever
    CHECK(result == LoopCheck::LockBusy);
    CHECK(waited >= 40ms && waited < 1000ms);
    CHECK(rig.controller.superviseLockBusyCount() == 1);
    rig.sink.release();
    holder.join();
    CHECK(stateOf(rig) == RobotState::Idle);
    CHECK(rig.motorsStopped());
}

TEST_CASE("p7.1 F7: controlStallTimeout is validated") {
    RobotControllerConfig low;
    low.controlStallTimeout = 49ms;
    CHECK_THROWS_AS(ControllerRig{low}, RobotControllerConfigError);
    RobotControllerConfig high;
    high.controlStallTimeout = 5001ms;
    CHECK_THROWS_AS(ControllerRig{high}, RobotControllerConfigError);
    RobotControllerConfig ok;
    ok.controlStallTimeout = 50ms;
    CHECK_NOTHROW(ControllerRig{ok});
}

// ── F7 end to end: real threads, real socket, stalled main loop ────────────

namespace {

// Simulates both HC-SR04s against the real steady clock: a falling TRIG edge
// starts an echo 0.2 ms later, 5.83 ms wide (100 cm). Called only inside
// GPIOManager's lock, so no extra locking is needed.
struct RealTimeEcho {
    using SC = std::chrono::steady_clock;
    std::map<unsigned, unsigned> echoForTrig;
    std::map<unsigned, bool> trigHigh;
    std::map<unsigned, SC::time_point> fallAt;

    void attach(MockGpioBackend& backend) {
        add(backend, testrig::bcm(PinRole::UltrasonicLeftTrig), testrig::bcm(PinRole::UltrasonicLeftEcho));
        add(backend, testrig::bcm(PinRole::UltrasonicRightTrig), testrig::bcm(PinRole::UltrasonicRightEcho));
        backend.setWriteObserver([this](unsigned line, Level level) {
            const auto it = echoForTrig.find(line);
            if (it == echoForTrig.end()) {
                return;
            }
            if (level == Level::High) {
                trigHigh[line] = true;
            } else if (trigHigh[line]) {
                trigHigh[line] = false;
                fallAt[it->second] = SC::now();
            }
        });
    }
    void add(MockGpioBackend& backend, unsigned trig, unsigned echo) {
        echoForTrig[trig] = echo;
        backend.setInputProvider(echo, [this, echo] {
            const auto it = fallAt.find(echo);
            if (it == fallAt.end()) {
                return Level::Low;
            }
            const auto t = SC::now() - it->second;
            return (t >= 200us && t < 200us + 5830us) ? Level::High : Level::Low;
        });
    }
};

int connectWithRetry(const std::string& path) {
    for (int i = 0; i < 300; ++i) {
        const int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
        sockaddr_un addr{};
        addr.sun_family = AF_UNIX;
        std::strncpy(addr.sun_path, path.c_str(), sizeof(addr.sun_path) - 1);
        if (::connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof addr) == 0) {
            timeval tv{3, 0};
            ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
            return fd;
        }
        ::close(fd);
        std::this_thread::sleep_for(10ms);
    }
    return -1;
}

Json request(int fd, const std::string& line) {
    const std::string data = line + "\n";
    (void)::send(fd, data.data(), data.size(), 0);
    std::string response;
    char c;
    while (::recv(fd, &c, 1, 0) == 1 && c != '\n') {
        response += c;
    }
    try {
        return Json::parse(response);
    } catch (...) {
        return Json(nullptr);
    }
}

}  // namespace

TEST_CASE("p7.1 F7 runtime: a stalled main loop is stopped by the supervisor thread") {
    char dirTemplate[] = "/tmp/pbstallXXXXXX";
    const char* dir = ::mkdtemp(dirTemplate);
    CHECK(dir != nullptr);
    const std::string sockPath = std::string(dir != nullptr ? dir : "/tmp") + "/s.sock";

    MockGpioBackend backend;
    backend.setEventRecording(false);
    RealTimeEcho echo;
    echo.attach(backend);
    backend.setInputLevel(testrig::bcm(PinRole::IrS3), Level::High);  // line under the centre sensor
    MockPwmChannel leftPwm("PWMA");
    MockPwmChannel rightPwm("PWMB");
    leftPwm.setHistoryRecording(false);
    rightPwm.setHistoryRecording(false);
    SteadyClock clock;

    std::atomic<bool> stallNow{false};
    RuntimeOptions options;
    SocketServerConfig sc;
    sc.path = sockPath;
    options.socket = sc;
    options.maxRunTime = std::chrono::seconds(30);  // backstop only
    options.lineSensors.polarity = SensorPolarity::ActiveHigh;
    options.afterControlStep = [&] {
        if (stallNow.exchange(false)) {
            std::this_thread::sleep_for(700ms);  // the main loop freezes
        }
    };
    std::atomic<bool> stop{false};
    std::ostringstream out;
    int rc = -1;
    std::thread runtime([&] { rc = runRobotRuntime(backend, leftPwm, rightPwm, clock, stop, options, out); });

    const int fd = connectWithRetry(sockPath);
    CHECK(fd >= 0);
    bool permitted = false;
    for (int i = 0; i < 100 && !permitted && fd >= 0; ++i) {
        const Json s = request(fd, R"({"command":"STATUS"})");
        permitted = s.isObject() && s.at("status").at("movementPermitted").asBool();
        if (!permitted) {
            std::this_thread::sleep_for(50ms);
        }
    }
    CHECK(permitted);
    CHECK(request(fd, R"({"command":"START"})").at("ok").asBool());
    bool moving = false;
    for (int i = 0; i < 40 && !moving; ++i) {
        const Json s = request(fd, R"({"command":"STATUS"})");
        moving = s.isObject() && s.at("status").at("motors").at("leftSpeed").asNumber() > 0.0;
        if (!moving) {
            std::this_thread::sleep_for(25ms);
        }
    }
    CHECK(moving);

    stallNow.store(true);  // the next control step freezes the main loop for 700 ms
    std::this_thread::sleep_for(150ms);  // steps run every ~20 ms: the freeze has begun
    const Json after = request(fd, R"({"command":"STATUS"})");  // answered after the stall
    CHECK(after.isObject() && after.at("state").asString() == "SAFETY_STOP");
    CHECK(after.isObject() && after.at("status").at("motors").at("leftSpeed").asNumber() == 0.0);
    const Json diag = request(fd, R"({"command":"DIAGNOSTICS"})");
    long stalledMs = -1;
    if (diag.isObject()) {
        for (const Json& e : diag.at("diagnostics").at("recentEvents").asArray()) {
            if (e.at("type").asString() == "CONTROL_LOOP_STALL") {
                const std::string d = e.at("detail").asString();
                const auto at = d.find("for ");
                stalledMs = at == std::string::npos ? -1 : std::strtol(d.c_str() + at + 4, nullptr, 10);
            }
        }
    }
    // Stopped DURING the 700 ms freeze, shortly after the 200 ms limit
    // (best effort timing: the margin allows for scheduling delays).
    CHECK(stalledMs > 200 && stalledMs < 650);

    stop.store(true);
    runtime.join();
    if (fd >= 0) {
        ::close(fd);
    }
    ::rmdir(dir != nullptr ? dir : "/nonexistent");
    CHECK(rc == 0);
    CHECK(leftPwm.dutyCycle() == 0.0 && rightPwm.dutyCycle() == 0.0);
    CHECK(backend.claimedCount() == 0);
    CHECK(!backend.wasEverHigh(testrig::bcm(PinRole::MotorStandby)));
}

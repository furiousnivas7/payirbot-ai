#include "TestHarness.h"
#include "UltrasonicRig.h"

#include <chrono>
#include <stdexcept>

using namespace payirbot;
using namespace std::chrono_literals;
using testrig::bcm;
using testrig::UltrasonicRig;

TEST_CASE("mock clock: now() returns then auto-advances; sleepFor advances exactly") {
    MockClock clock(2us);
    CHECK(clock.now() == 0ns);
    CHECK(clock.now() == 2us);
    CHECK(clock.peekNow() == 4us);
    CHECK(clock.peekNow() == 4us);  // peek does not advance
    clock.sleepFor(10us);
    CHECK(clock.peekNow() == 14us);
    CHECK(clock.sleeps().size() == 1);
    CHECK(clock.sleeps().size() > 0 && clock.sleeps()[0] == 10us);
    CHECK(clock.nowCalls() == 2);
}

TEST_CASE("mock clock: rejects a non-advancing tick and negative durations") {
    CHECK_THROWS_AS(MockClock(0ns), std::invalid_argument);
    MockClock clock;
    CHECK_THROWS_AS(clock.sleepFor(-1ns), std::invalid_argument);
    CHECK_THROWS_AS(clock.advance(-1ns), std::invalid_argument);
}

TEST_CASE("echo sim: trigger pulse width, rising and falling edges follow the clock") {
    UltrasonicRig rig;
    rig.left(EchoScenario::echo(500us, 1000us));
    const unsigned trig = bcm(PinRole::UltrasonicLeftTrig);
    const unsigned echo = bcm(PinRole::UltrasonicLeftEcho);

    CHECK(rig.gpio.read(echo) == Level::Low);  // never triggered
    rig.clock.advance(100us);
    rig.gpio.write(trig, Level::High);
    rig.clock.advance(10us);
    CHECK(rig.gpio.read(echo) == Level::Low);  // TRIG still high
    rig.gpio.write(trig, Level::Low);          // trigger end at 110 us
    CHECK(rig.echo.triggers().size() == 1);
    CHECK(rig.echo.triggers().size() > 0 && rig.echo.triggers()[0].start == 100us);
    CHECK(rig.echo.triggers().size() > 0 && rig.echo.triggers()[0].width == 10us);

    rig.clock.advance(499us);
    CHECK(rig.gpio.read(echo) == Level::Low);   // 1 us before the rising edge
    rig.clock.advance(1us);
    CHECK(rig.gpio.read(echo) == Level::High);  // rising edge
    rig.clock.advance(999us);
    CHECK(rig.gpio.read(echo) == Level::High);  // last microsecond
    rig.clock.advance(1us);
    CHECK(rig.gpio.read(echo) == Level::Low);   // falling edge
}

TEST_CASE("echo sim: no-echo stays LOW, stuck-high is HIGH even before a trigger") {
    UltrasonicRig rig;
    rig.left(EchoScenario::noEcho());
    rig.right(EchoScenario::stuckHigh());
    const unsigned trig = bcm(PinRole::UltrasonicLeftTrig);
    rig.gpio.write(trig, Level::High);
    rig.clock.advance(10us);
    rig.gpio.write(trig, Level::Low);
    for (int i = 0; i < 100; ++i) {
        rig.clock.advance(100us);
        CHECK(rig.gpio.read(bcm(PinRole::UltrasonicLeftEcho)) == Level::Low);
    }
    CHECK(rig.gpio.read(bcm(PinRole::UltrasonicRightEcho)) == Level::High);
}

TEST_CASE("echo sim: counts a trigger that starts while another echo is in flight") {
    UltrasonicRig rig;
    rig.left(EchoScenario::echo(500us, 5000us));
    const unsigned leftTrig = bcm(PinRole::UltrasonicLeftTrig);
    const unsigned rightTrig = bcm(PinRole::UltrasonicRightTrig);
    rig.gpio.write(leftTrig, Level::High);
    rig.clock.advance(10us);
    rig.gpio.write(leftTrig, Level::Low);
    rig.clock.advance(1000us);  // left echo still HIGH
    rig.gpio.write(rightTrig, Level::High);
    CHECK(rig.echo.overlapCount() == 1);
    rig.gpio.write(rightTrig, Level::Low);
    rig.clock.advance(10000us);  // left echo finished
    rig.gpio.write(rightTrig, Level::High);
    rig.gpio.write(rightTrig, Level::Low);
    CHECK(rig.echo.overlapCount() == 1);
    CHECK(rig.echo.triggerCount(rightTrig) == 2);
}

TEST_CASE("echo sim: simulated GPIO failures come from the mock backend") {
    UltrasonicRig rig;
    rig.gpio.failReadOf(bcm(PinRole::UltrasonicLeftEcho));
    rig.gpio.failWriteOf(bcm(PinRole::UltrasonicRightTrig));
    CHECK_THROWS_AS(rig.gpio.read(bcm(PinRole::UltrasonicLeftEcho)), GpioError);
    CHECK_THROWS_AS(rig.gpio.write(bcm(PinRole::UltrasonicRightTrig), Level::High), GpioError);
    CHECK(rig.echo.triggers().empty());
}

TEST_CASE("echo sim: a changed scenario applies from the next trigger, not to an echo in flight") {
    UltrasonicRig rig;
    rig.left(EchoScenario::echo(100us, 200us));
    const unsigned trig = bcm(PinRole::UltrasonicLeftTrig);
    const unsigned echo = bcm(PinRole::UltrasonicLeftEcho);
    rig.gpio.write(trig, Level::High);
    rig.clock.advance(10us);
    rig.gpio.write(trig, Level::Low);
    rig.left(EchoScenario::echo(100us, 50ms));  // change while the first echo is in flight
    rig.clock.advance(250us);
    CHECK(rig.gpio.read(echo) == Level::High);
    rig.clock.advance(100us);
    CHECK(rig.gpio.read(echo) == Level::Low);  // first echo kept its 200 us width
    rig.gpio.write(trig, Level::High);
    rig.clock.advance(10us);
    rig.gpio.write(trig, Level::Low);
    rig.clock.advance(10ms);
    CHECK(rig.gpio.read(echo) == Level::High);  // second ping uses the new 50 ms width
}

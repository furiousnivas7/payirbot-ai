#include "TestHarness.h"

#include "payirbot/MockGpioBackend.h"

using namespace payirbot;

TEST_CASE("mock backend: output starts at the requested level") {
    MockGpioBackend gpio;
    gpio.claimOutput(25, Level::Low, "test");
    CHECK(gpio.isClaimed(25));
    CHECK(gpio.levelOf(25) == Level::Low);
    CHECK(!gpio.wasEverHigh(25));
}

TEST_CASE("mock backend: rejects double claims and busy lines") {
    MockGpioBackend gpio;
    gpio.claimOutput(25, Level::Low, "first");
    CHECK_THROWS_AS(gpio.claimOutput(25, Level::Low, "second"), GpioBusyError);
    CHECK_THROWS_AS(gpio.claimInput(25, Bias::Unchanged, "second"), GpioBusyError);
    gpio.markBusy(5);
    CHECK_THROWS_AS(gpio.claimInput(5, Bias::Unchanged, "x"), GpioBusyError);
}

TEST_CASE("mock backend: rejects writes to inputs and unclaimed lines") {
    MockGpioBackend gpio;
    gpio.claimInput(5, Bias::Unchanged, "ir");
    CHECK_THROWS_AS(gpio.write(5, Level::High), GpioError);
    CHECK_THROWS_AS(gpio.write(6, Level::Low), GpioError);
    CHECK_THROWS_AS(gpio.read(6), GpioError);
}

TEST_CASE("mock backend: inputs return the simulated level") {
    MockGpioBackend gpio;
    gpio.claimInput(5, Bias::Unchanged, "ir");
    CHECK(gpio.read(5) == Level::Low);
    gpio.setInputLevel(5, Level::High);
    CHECK(gpio.read(5) == Level::High);
}

TEST_CASE("mock backend: released lines can be claimed again") {
    MockGpioBackend gpio;
    gpio.claimOutput(25, Level::Low, "a");
    gpio.release(25);
    CHECK(!gpio.isClaimed(25));
    CHECK_NOTHROW(gpio.claimOutput(25, Level::Low, "b"));
}

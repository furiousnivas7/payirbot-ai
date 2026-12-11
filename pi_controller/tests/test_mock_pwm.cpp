#include "TestHarness.h"

#include "payirbot/MockPwmChannel.h"

#include <limits>

using namespace payirbot;

TEST_CASE("mock pwm: starts at zero duty and unconfigured frequency") {
    MockPwmChannel pwm("PWMA");
    CHECK(pwm.name() == "PWMA");
    CHECK(pwm.dutyCycle() == 0.0);
    CHECK(pwm.frequencyHz() == 0u);
    CHECK(!pwm.wasEverNonZero());
}

TEST_CASE("mock pwm: frequency is configurable within range") {
    MockPwmChannel pwm("PWMA");
    pwm.setFrequencyHz(1000);
    CHECK(pwm.frequencyHz() == 1000u);
    pwm.setFrequencyHz(MockPwmChannel::kMaxFrequencyHz);
    CHECK(pwm.frequencyHz() == MockPwmChannel::kMaxFrequencyHz);
    CHECK_THROWS_AS(pwm.setFrequencyHz(0), PwmError);
    CHECK_THROWS_AS(pwm.setFrequencyHz(MockPwmChannel::kMaxFrequencyHz + 1), PwmError);
    CHECK(pwm.frequencyHz() == MockPwmChannel::kMaxFrequencyHz);   // unchanged after rejection
}

TEST_CASE("mock pwm: duty cycle accepts [0, 1] and records history") {
    MockPwmChannel pwm("PWMB");
    pwm.setDutyCycle(0.0);
    pwm.setDutyCycle(0.25);
    pwm.setDutyCycle(1.0);
    pwm.setDutyCycle(0.0);
    CHECK(pwm.dutyCycle() == 0.0);
    CHECK(pwm.wasEverNonZero());
    CHECK((pwm.dutyHistory() == std::vector<double>{0.0, 0.25, 1.0, 0.0}));
}

TEST_CASE("mock pwm: invalid duty cycles are rejected and leave the channel unchanged") {
    MockPwmChannel pwm("PWMA");
    pwm.setDutyCycle(0.4);
    CHECK_THROWS_AS(pwm.setDutyCycle(-0.01), PwmError);
    CHECK_THROWS_AS(pwm.setDutyCycle(1.01), PwmError);
    CHECK_THROWS_AS(pwm.setDutyCycle(std::numeric_limits<double>::quiet_NaN()), PwmError);
    CHECK_THROWS_AS(pwm.setDutyCycle(std::numeric_limits<double>::infinity()), PwmError);
    CHECK(pwm.dutyCycle() == 0.4);
    CHECK(pwm.dutyHistory().size() == 1u);
}

TEST_CASE("mock pwm: simulated failures throw without changing the duty") {
    MockPwmChannel pwm("PWMA");
    pwm.failNextDutyWrites(1);
    CHECK_THROWS_AS(pwm.setDutyCycle(0.5), PwmError);
    CHECK(pwm.dutyCycle() == 0.0);
    CHECK_NOTHROW(pwm.setDutyCycle(0.5));
    CHECK(pwm.dutyCycle() == 0.5);
}

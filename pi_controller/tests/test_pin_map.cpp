#include "TestHarness.h"

#include "payirbot/PinMap.h"

#include <set>

using namespace payirbot;

TEST_CASE("pin map: approved allocation is valid") {
    const auto problems = validatePinMap();
    for (const auto& problem : problems) {
        std::cerr << "    " << problem << '\n';
    }
    CHECK(problems.empty());
}

TEST_CASE("pin map: matches the approved Phase 0 table") {
    CHECK(pinFor(PinRole::MotorPwmA).bcm == 12);
    CHECK(pinFor(PinRole::MotorAIn1).bcm == 23);
    CHECK(pinFor(PinRole::MotorAIn2).bcm == 24);
    CHECK(pinFor(PinRole::MotorPwmB).bcm == 13);
    CHECK(pinFor(PinRole::MotorBIn1).bcm == 27);
    CHECK(pinFor(PinRole::MotorBIn2).bcm == 22);
    CHECK(pinFor(PinRole::MotorStandby).bcm == 25);
    CHECK(pinFor(PinRole::IrS1).bcm == 5);
    CHECK(pinFor(PinRole::IrS2).bcm == 6);
    CHECK(pinFor(PinRole::IrS3).bcm == 16);
    CHECK(pinFor(PinRole::IrS4).bcm == 20);
    CHECK(pinFor(PinRole::IrS5).bcm == 21);
    CHECK(pinFor(PinRole::UltrasonicLeftTrig).bcm == 17);
    CHECK(pinFor(PinRole::UltrasonicLeftEcho).bcm == 18);
    CHECK(pinFor(PinRole::UltrasonicRightTrig).bcm == 26);
    CHECK(pinFor(PinRole::UltrasonicRightEcho).bcm == 19);
    CHECK(pinFor(PinRole::ServoSignal).bcm == 4);
}

TEST_CASE("pin map: sensors are inputs, actuators are outputs") {
    for (const auto role : {PinRole::IrS1, PinRole::IrS2, PinRole::IrS3, PinRole::IrS4, PinRole::IrS5,
                            PinRole::UltrasonicLeftEcho, PinRole::UltrasonicRightEcho}) {
        CHECK(pinFor(role).direction == PinDirection::Input);
    }
    for (const auto role : {PinRole::MotorStandby, PinRole::MotorPwmA, PinRole::MotorPwmB,
                            PinRole::MotorAIn1, PinRole::MotorAIn2, PinRole::MotorBIn1,
                            PinRole::MotorBIn2, PinRole::UltrasonicLeftTrig,
                            PinRole::UltrasonicRightTrig, PinRole::ServoSignal}) {
        CHECK(pinFor(role).direction == PinDirection::Output);
    }
}

TEST_CASE("pin map: header lookup catches a wrong physical pin") {
    CHECK(physicalPinForBcm(25) == 22u);
    CHECK(physicalPinForBcm(4) == 7u);
    CHECK(physicalPinForBcm(12) == 32u);
    CHECK(!physicalPinForBcm(28).has_value());   // not on the 40-pin header
    CHECK(physicalPinForBcm(25) != 25u);         // BCM number != physical pin
}

#pragma once
// Approved Raspberry Pi 4 pin allocation (BCM numbering), Phase 0 audit.
// Changing an assignment here is a wiring change: update the wiring docs and
// get it approved first.

#include <array>
#include <optional>
#include <string>
#include <vector>

namespace payirbot {

enum class PinDirection { Input, Output };

enum class PinRole {
    MotorStandby,      // TB6612 STBY: LOW = driver disabled
    MotorPwmA,         // left motor pair speed
    MotorAIn1,
    MotorAIn2,
    MotorPwmB,         // right motor pair speed
    MotorBIn1,
    MotorBIn2,
    IrS1,
    IrS2,
    IrS3,
    IrS4,
    IrS5,
    UltrasonicLeftTrig,
    UltrasonicLeftEcho,
    UltrasonicRightTrig,
    UltrasonicRightEcho,
    ServoSignal,
};

struct PinAssignment {
    PinRole role;
    unsigned bcm;
    unsigned physical;
    PinDirection direction;
    const char* name;
};

inline constexpr std::array<PinAssignment, 17> kPinMap{{
    {PinRole::MotorStandby,        25, 22, PinDirection::Output, "TB6612_STBY"},
    {PinRole::MotorPwmA,           12, 32, PinDirection::Output, "TB6612_PWMA"},
    {PinRole::MotorAIn1,           23, 16, PinDirection::Output, "TB6612_AIN1"},
    {PinRole::MotorAIn2,           24, 18, PinDirection::Output, "TB6612_AIN2"},
    {PinRole::MotorPwmB,           13, 33, PinDirection::Output, "TB6612_PWMB"},
    {PinRole::MotorBIn1,           27, 13, PinDirection::Output, "TB6612_BIN1"},
    {PinRole::MotorBIn2,           22, 15, PinDirection::Output, "TB6612_BIN2"},
    {PinRole::IrS1,                 5, 29, PinDirection::Input,  "IR_S1"},
    {PinRole::IrS2,                 6, 31, PinDirection::Input,  "IR_S2"},
    {PinRole::IrS3,                16, 36, PinDirection::Input,  "IR_S3"},
    {PinRole::IrS4,                20, 38, PinDirection::Input,  "IR_S4"},
    {PinRole::IrS5,                21, 40, PinDirection::Input,  "IR_S5"},
    {PinRole::UltrasonicLeftTrig,  17, 11, PinDirection::Output, "US_LEFT_TRIG"},
    {PinRole::UltrasonicLeftEcho,  18, 12, PinDirection::Input,  "US_LEFT_ECHO"},
    {PinRole::UltrasonicRightTrig, 26, 37, PinDirection::Output, "US_RIGHT_TRIG"},
    {PinRole::UltrasonicRightEcho, 19, 35, PinDirection::Input,  "US_RIGHT_ECHO"},
    {PinRole::ServoSignal,          4,  7, PinDirection::Output, "SERVO_SIGNAL"},
}};

// BCM lines that must never be used: ID EEPROM (0, 1), I2C1 (2, 3), UART0 (14, 15).
inline constexpr std::array<unsigned, 6> kReservedBcm{{0, 1, 2, 3, 14, 15}};

const PinAssignment& pinFor(PinRole role);

// Physical 40-pin header position of a BCM GPIO on the Raspberry Pi 4.
std::optional<unsigned> physicalPinForBcm(unsigned bcm);

// Empty when the map is valid; otherwise one message per problem.
std::vector<std::string> validatePinMap();

}  // namespace payirbot

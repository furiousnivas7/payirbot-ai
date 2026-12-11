#pragma once
// Full mock robot for controller/protocol tests: mock GPIO + clock + HC-SR04
// simulator + mock PWM + real motor driver, line sensors, ultrasonic sensors
// and RobotController. Nothing physical: STBY stays LOW throughout.

#include "UltrasonicRig.h"

#include "payirbot/LineSensorArray.h"
#include "payirbot/MockPwmChannel.h"
#include "payirbot/RobotController.h"
#include "payirbot/TB6612MotorDriver.h"
#include "payirbot/UltrasonicSensor.h"

#include <array>
#include <cstdint>

namespace testrig {

// Phase 7: a clock for the controller that wraps the rig's MockClock (bound
// while the rig is constructed, before the controller first reads it).
struct ClockAdapter : payirbot::IClock {
    payirbot::MockClock* inner = nullptr;
    payirbot::IClock& bind(payirbot::MockClock& clock) {
        inner = &clock;
        return *this;
    }
};

inline payirbot::LineSensorConfig activeHighSensors() {
    payirbot::LineSensorConfig c;
    c.polarity = payirbot::SensorPolarity::ActiveHigh;
    return c;
}

struct ControllerRig : UltrasonicRig {
    payirbot::MockPwmChannel leftPwm{"PWMA"};
    payirbot::MockPwmChannel rightPwm{"PWMB"};
    payirbot::TB6612MotorDriver motors{manager, leftPwm, rightPwm};
    payirbot::LineSensorArray line{manager, activeHighSensors()};
    payirbot::UltrasonicSensor leftUs{manager, clock, payirbot::leftUltrasonicConfig()};
    payirbot::UltrasonicSensor rightUs{manager, clock, payirbot::rightUltrasonicConfig()};
    payirbot::RobotController controller;

    // controllerClock: optional clock for the controller (and its obstacle
    // detector) instead of the rig's MockClock; sensors always use the
    // MockClock. Phase 7 uses it to interleave commands mid-scan and to pin
    // exact timestamps at timeout boundaries. It must outlive the rig.
    explicit ControllerRig(payirbot::RobotControllerConfig config = {}, ClockAdapter* controllerClock = nullptr,
                           payirbot::ILineLog* log = nullptr)
        : controller(motors, line, leftUs, rightUs,
                     controllerClock != nullptr ? controllerClock->bind(clock) : static_cast<payirbot::IClock&>(clock),
                     config, log) {
        setObstacles(100.0, 100.0);
        setLine(0b00100);
    }

    void setObstacles(double leftCm, double rightCm) {
        left(payirbot::EchoScenario::forDistance(leftCm));
        right(payirbot::EchoScenario::forDistance(rightCm));
    }

    // Left-to-right mask, bit 4 = leftmost (S1 is leftmost, active HIGH).
    void setLine(std::uint8_t mask) {
        static constexpr std::array<payirbot::PinRole, 5> kIr{{payirbot::PinRole::IrS1, payirbot::PinRole::IrS2,
                                                               payirbot::PinRole::IrS3, payirbot::PinRole::IrS4,
                                                               payirbot::PinRole::IrS5}};
        for (unsigned i = 0; i < 5; ++i) {
            const bool on = ((mask >> (4u - i)) & 1u) != 0;
            gpio.setInputLevel(bcm(kIr[i]), on ? payirbot::Level::High : payirbot::Level::Low);
        }
    }

    void scans(int n) {
        for (int i = 0; i < n; ++i) {
            controller.scanObstacles();
        }
    }

    // Three clear scans, then START: the robot is line following.
    void startFollowing(payirbot::ClientId client = payirbot::kLocalClient) {
        setObstacles(100.0, 100.0);
        scans(3);
        controller.start(client);
    }

    double leftDuty() const { return leftPwm.dutyCycle(); }
    double rightDuty() const { return rightPwm.dutyCycle(); }
    bool motorsStopped() const { return leftPwm.dutyCycle() == 0.0 && rightPwm.dutyCycle() == 0.0; }
    bool stbyNeverHigh() const { return !gpio.wasEverHigh(bcm(payirbot::PinRole::MotorStandby)); }

    bool hasEvent(const std::string& type) const {
        for (const auto& e : controller.diagnostics().recentEvents) {
            if (e.type == type) {
                return true;
            }
        }
        return false;
    }
};

}  // namespace testrig

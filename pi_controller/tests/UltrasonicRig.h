#pragma once
// Shared test rig: mock GPIO + mock clock + simulated HC-SR04 pair + GPIOManager.
// Member order matters: the manager is destroyed first (its shutdown writes
// reach the simulator while it is still alive).

#include "payirbot/GPIOManager.h"
#include "payirbot/MockClock.h"
#include "payirbot/MockGpioBackend.h"
#include "payirbot/MockUltrasonicEcho.h"
#include "payirbot/PinMap.h"

namespace testrig {

inline unsigned bcm(payirbot::PinRole role) {
    return payirbot::pinFor(role).bcm;
}

struct UltrasonicRig {
    payirbot::MockGpioBackend gpio;
    payirbot::MockClock clock;
    payirbot::MockUltrasonicEcho echo{gpio, clock};
    payirbot::GPIOManager manager{gpio};

    UltrasonicRig() {
        using payirbot::PinRole;
        echo.addSensor(bcm(PinRole::UltrasonicLeftTrig), bcm(PinRole::UltrasonicLeftEcho));
        echo.addSensor(bcm(PinRole::UltrasonicRightTrig), bcm(PinRole::UltrasonicRightEcho));
    }

    void left(payirbot::EchoScenario s) { echo.setScenario(bcm(payirbot::PinRole::UltrasonicLeftEcho), s); }
    void right(payirbot::EchoScenario s) { echo.setScenario(bcm(payirbot::PinRole::UltrasonicRightEcho), s); }
};

}  // namespace testrig

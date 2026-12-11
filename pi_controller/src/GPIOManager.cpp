#include "payirbot/GPIOManager.h"

#include <algorithm>
#include <exception>

namespace payirbot {

namespace {

// Lower rank = claimed earlier and driven LOW earlier on shutdown.
int safetyRank(PinRole role) {
    switch (role) {
        case PinRole::MotorStandby:
            return 0;  // disable the motor driver before anything else
        case PinRole::MotorPwmA:
        case PinRole::MotorPwmB:
            return 1;  // zero speed
        case PinRole::MotorAIn1:
        case PinRole::MotorAIn2:
        case PinRole::MotorBIn1:
        case PinRole::MotorBIn2:
            return 2;  // direction lines: LOW/LOW = motor stopped
        case PinRole::UltrasonicLeftTrig:
        case PinRole::UltrasonicRightTrig:
        case PinRole::ServoSignal:
            return 3;
        default:
            return 4;  // inputs
    }
}

std::string describe(const PinAssignment& pin) {
    return std::string(pin.name) + " (BCM " + std::to_string(pin.bcm) + ", pin " +
           std::to_string(pin.physical) + ")";
}

}  // namespace

std::vector<PinAssignment> GPIOManager::claimOrder() {
    std::vector<PinAssignment> order(kPinMap.begin(), kPinMap.end());
    std::stable_sort(order.begin(), order.end(), [](const PinAssignment& a, const PinAssignment& b) {
        return safetyRank(a.role) < safetyRank(b.role);
    });
    return order;
}

GPIOManager::GPIOManager(IGpioBackend& backend, std::ostream* log)
    : backend_(backend), log_(log), backendName_(backend.name()) {
    const auto problems = validatePinMap();
    if (!problems.empty()) {
        throw GpioError("invalid pin map: " + problems.front());
    }

    try {
        for (const auto& pin : claimOrder()) {
            claim(pin);
        }
    } catch (...) {
        std::vector<std::string> errors;
        safeOutputsNoThrow(errors);
        releaseAllNoThrow(errors);
        logLine("GPIO initialisation failed; all claimed lines driven LOW and released");
        throw;
    }
    active_ = true;
    logLine("GPIO initialised on backend '" + backendName_ + "': " + std::to_string(claimed_.size()) +
            " lines claimed, all outputs LOW, STBY LOW");
}

GPIOManager::~GPIOManager() {
    shutdown();
}

void GPIOManager::claim(const PinAssignment& pin) {
    if (pin.direction == PinDirection::Output) {
        backend_.claimOutput(pin.bcm, Level::Low, std::string("payirbot:") + pin.name);
    } else {
        backend_.claimInput(pin.bcm, Bias::Unchanged, std::string("payirbot:") + pin.name);
    }
    claimed_.push_back(pin);
}

bool GPIOManager::owns(PinRole role) const {
    const std::lock_guard<std::mutex> lock(mutex_);
    return std::any_of(claimed_.begin(), claimed_.end(),
                       [role](const PinAssignment& pin) { return pin.role == role; });
}

void GPIOManager::setOutput(PinRole role, Level level) {
    const std::lock_guard<std::mutex> lock(mutex_);
    const PinAssignment& pin = pinFor(role);
    if (!active_) {
        throw GpioError("GPIO is shut down; cannot drive " + describe(pin));
    }
    if (pin.direction != PinDirection::Output) {
        throw GpioError(describe(pin) + " is an input");
    }
    if (role == PinRole::MotorStandby && level == Level::High && !kMotorPowerAllowed) {
        throw MotorPowerLockedError(
            "motor power is locked: STBY stays LOW (build with PAYIRBOT_ALLOW_MOTOR_POWER=ON "
            "only after the electrical setup is verified)");
    }
    backend_.write(pin.bcm, level);
}

Level GPIOManager::readInput(PinRole role) {
    const std::lock_guard<std::mutex> lock(mutex_);
    const PinAssignment& pin = pinFor(role);
    if (!active_) {
        throw GpioError("GPIO is shut down; cannot read " + describe(pin));
    }
    if (pin.direction != PinDirection::Input) {
        throw GpioError(describe(pin) + " is an output");
    }
    return backend_.read(pin.bcm);
}

void GPIOManager::driveAllOutputsSafe() {
    const std::lock_guard<std::mutex> lock(mutex_);
    std::vector<std::string> errors;
    safeOutputsNoThrow(errors);
    if (!errors.empty()) {
        throw GpioError("could not drive all outputs LOW: " + errors.front());
    }
}

void GPIOManager::safeOutputsNoThrow(std::vector<std::string>& errors) noexcept {
    // claimed_ is already in safety order, so STBY is written first.
    for (const auto& pin : claimed_) {
        if (pin.direction != PinDirection::Output) {
            continue;
        }
        try {
            backend_.write(pin.bcm, Level::Low);
        } catch (const std::exception& error) {
            errors.push_back(describe(pin) + ": " + error.what());
        } catch (...) {
            errors.push_back(describe(pin) + ": unknown error");
        }
    }
}

void GPIOManager::releaseAllNoThrow(std::vector<std::string>& errors) noexcept {
    for (auto it = claimed_.rbegin(); it != claimed_.rend(); ++it) {
        try {
            backend_.release(it->bcm);
        } catch (const std::exception& error) {
            errors.push_back(describe(*it) + " release: " + error.what());
        } catch (...) {
            errors.push_back(describe(*it) + " release: unknown error");
        }
    }
    claimed_.clear();
}

void GPIOManager::shutdown() noexcept {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!active_) {
        return;
    }
    active_ = false;
    safeOutputsNoThrow(shutdownErrors_);
    releaseAllNoThrow(shutdownErrors_);
    if (shutdownErrors_.empty()) {
        logLine("GPIO shut down: all outputs LOW (STBY first), all lines released");
    } else {
        logLine("GPIO shut down with " + std::to_string(shutdownErrors_.size()) + " error(s)");
    }
}

void GPIOManager::logLine(const std::string& message) const {
    if (log_ != nullptr) {
        try {
            *log_ << "[gpio] " << message << '\n';
        } catch (...) {
            // logging must never break safety handling
        }
    }
}

}  // namespace payirbot

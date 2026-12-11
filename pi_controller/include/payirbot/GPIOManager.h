#pragma once
// Owns every GPIO line in kPinMap for the lifetime of the object (RAII).
//
// Safety rules enforced here:
//   - Lines are claimed in a fixed safe order: TB6612 STBY first (LOW, so the
//     motor driver is disabled before anything else exists), then PWM and
//     direction lines LOW, then the other outputs LOW, then inputs.
//   - Every output is claimed already LOW; nothing is ever briefly HIGH.
//   - If any claim fails, everything already claimed is driven LOW and
//     released before the error is rethrown (no half-initialised state).
//   - STBY cannot be driven HIGH unless the build enables motor power
//     (CMake option PAYIRBOT_ALLOW_MOTOR_POWER, OFF by default).
//   - Shutdown (also run by the destructor) drives STBY LOW first, then all
//     other outputs LOW, then releases every line. It never throws.
//
// Thread safety (Phase 6): every public method takes an internal mutex, so
// the obstacle-scan thread (TRIG/ECHO) and the control thread (IR inputs,
// motor lines) can share one manager. The backend is only ever called with
// that mutex held.
//
// The backend must outlive the manager.

#include "payirbot/GpioBackend.h"
#include "payirbot/PinMap.h"

#include <atomic>
#include <mutex>
#include <ostream>
#include <string>
#include <vector>

#ifndef PAYIRBOT_MOTOR_POWER_ALLOWED
#define PAYIRBOT_MOTOR_POWER_ALLOWED 0
#endif

namespace payirbot {

class MotorPowerLockedError : public GpioError {
public:
    using GpioError::GpioError;
};

class GPIOManager {
public:
    static constexpr bool kMotorPowerAllowed = PAYIRBOT_MOTOR_POWER_ALLOWED != 0;

    // Claims every line; throws GpioError (after a full rollback) on failure.
    explicit GPIOManager(IGpioBackend& backend, std::ostream* log = nullptr);
    ~GPIOManager();

    GPIOManager(const GPIOManager&) = delete;
    GPIOManager& operator=(const GPIOManager&) = delete;
    GPIOManager(GPIOManager&&) = delete;
    GPIOManager& operator=(GPIOManager&&) = delete;

    // Drive an output line. Throws for inputs, after shutdown, or for
    // STBY HIGH while motor power is locked.
    void setOutput(PinRole role, Level level);
    Level readInput(PinRole role);

    // STBY LOW first, then every other output LOW. Lines stay claimed.
    void driveAllOutputsSafe();

    // Safe outputs, then release every line. Idempotent; never throws.
    void shutdown() noexcept;

    bool isActive() const { return active_; }
    bool owns(PinRole role) const;
    const std::string& backendName() const { return backendName_; }

    // Problems met during shutdown (empty when it was clean).
    const std::vector<std::string>& shutdownErrors() const { return shutdownErrors_; }

    // Lines in the order they are claimed (outputs safest-first, then inputs).
    static std::vector<PinAssignment> claimOrder();

private:
    void claim(const PinAssignment& pin);
    void safeOutputsNoThrow(std::vector<std::string>& errors) noexcept;
    void releaseAllNoThrow(std::vector<std::string>& errors) noexcept;
    void logLine(const std::string& message) const;

    IGpioBackend& backend_;
    std::ostream* log_;
    std::string backendName_;
    std::vector<PinAssignment> claimed_;   // in claim order
    std::vector<std::string> shutdownErrors_;
    std::atomic<bool> active_{false};
    mutable std::mutex mutex_;
};

}  // namespace payirbot

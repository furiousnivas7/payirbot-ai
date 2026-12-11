#pragma once
// Phase 1 controller lifecycle: initialise GPIO safely, report readiness in
// the IDLE state (no movement, STBY LOW), wait for a stop request, shut down
// safely. Later phases add the robot state machine and command server here.

#include "payirbot/GpioBackend.h"

#include <atomic>
#include <chrono>
#include <optional>
#include <ostream>

namespace payirbot {

struct LifecycleOptions {
    // Stop after this long even without a signal (used by tests and smoke runs).
    std::optional<std::chrono::milliseconds> maxRunTime;
    std::chrono::milliseconds pollInterval{50};
};

// Exit codes: 0 = clean shutdown, 1 = GPIO initialisation failed,
// 3 = shutdown reported errors.
int runController(IGpioBackend& backend, const std::atomic<bool>& stop,
                  const LifecycleOptions& options, std::ostream& out);

}  // namespace payirbot

#pragma once
// Injectable time source for code that measures short intervals (Phase 4:
// HC-SR04 echo timing). Production will use a monotonic clock; unit tests use
// MockClock so no test sleeps or depends on wall-clock time.
//
// Contract for implementations:
//   - now() is monotonic (never goes backwards) and keeps advancing between
//     calls over real time. Polling loops rely on this to reach their
//     timeouts.
//   - sleepFor(d) blocks for at least d (it may overshoot; on Linux a short
//     sleep typically overshoots by tens of microseconds). d must be >= 0.
//
// No real implementation exists yet: the Raspberry Pi timing backend is
// chosen after the Pi diagnostics are reviewed.

#include <chrono>

namespace payirbot {

class IClock {
public:
    using Duration = std::chrono::nanoseconds;

    virtual ~IClock() = default;

    // Time since an arbitrary fixed origin.
    virtual Duration now() = 0;

    // Block for at least `duration`.
    virtual void sleepFor(Duration duration) = 0;
};

}  // namespace payirbot

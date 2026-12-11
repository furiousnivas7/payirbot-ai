#pragma once
// Deterministic test clock. Time only moves when the code under test asks for
// it, so results are identical on every run:
//   - now() returns the current time, then advances it by `autoAdvance`.
//     This models the cost of one poll iteration, so busy-wait loops make
//     progress and reach their timeouts. autoAdvance must be > 0.
//   - sleepFor(d) advances time by exactly d and records d.
//   - peekNow() reads the time without advancing it (for simulators).

#include "payirbot/Clock.h"

#include <cstddef>
#include <vector>

namespace payirbot {

class MockClock final : public IClock {
public:
    explicit MockClock(Duration autoAdvance = std::chrono::microseconds(1));

    Duration now() override;
    void sleepFor(Duration duration) override;

    Duration peekNow() const { return now_; }
    void advance(Duration duration);

    const std::vector<Duration>& sleeps() const { return sleeps_; }
    std::size_t nowCalls() const { return nowCalls_; }

private:
    Duration autoAdvance_;
    Duration now_{0};
    std::vector<Duration> sleeps_;
    std::size_t nowCalls_ = 0;
};

}  // namespace payirbot

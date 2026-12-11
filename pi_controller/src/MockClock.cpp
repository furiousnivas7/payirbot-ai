#include "payirbot/MockClock.h"

#include <stdexcept>

namespace payirbot {

MockClock::MockClock(Duration autoAdvance) : autoAdvance_(autoAdvance) {
    if (autoAdvance_ <= Duration::zero()) {
        // A clock that never advances would hang every polling loop.
        throw std::invalid_argument("MockClock autoAdvance must be > 0");
    }
}

IClock::Duration MockClock::now() {
    const Duration current = now_;
    now_ += autoAdvance_;
    ++nowCalls_;
    return current;
}

void MockClock::sleepFor(Duration duration) {
    if (duration < Duration::zero()) {
        throw std::invalid_argument("MockClock::sleepFor: negative duration");
    }
    sleeps_.push_back(duration);
    now_ += duration;
}

void MockClock::advance(Duration duration) {
    if (duration < Duration::zero()) {
        throw std::invalid_argument("MockClock::advance: negative duration");
    }
    now_ += duration;
}

}  // namespace payirbot

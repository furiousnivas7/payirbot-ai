#include "payirbot/SteadyClock.h"

#include <chrono>
#include <thread>

namespace payirbot {

IClock::Duration SteadyClock::now() {
    return std::chrono::duration_cast<Duration>(std::chrono::steady_clock::now().time_since_epoch());
}

void SteadyClock::sleepFor(Duration duration) {
    if (duration > Duration::zero()) {
        std::this_thread::sleep_for(duration);
    }
}

}  // namespace payirbot

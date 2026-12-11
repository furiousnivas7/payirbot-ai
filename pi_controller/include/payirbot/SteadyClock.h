#pragma once
// IClock over std::chrono::steady_clock (monotonic) and
// std::this_thread::sleep_for. Portable C++, not a Raspberry Pi hardware
// backend: it reads no GPIO and needs no device access. Used by the running
// controller executable; unit tests use MockClock. Thread-safe (stateless).

#include "payirbot/Clock.h"

namespace payirbot {

class SteadyClock final : public IClock {
public:
    Duration now() override;
    void sleepFor(Duration duration) override;
};

}  // namespace payirbot

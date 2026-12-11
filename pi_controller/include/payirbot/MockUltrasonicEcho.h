#pragma once
// Test-only HC-SR04 simulator. It watches TRIG writes on a MockGpioBackend
// and answers ECHO reads according to the MockClock, so UltrasonicSensor runs
// its real timing code against simulated hardware.
//
// Per sensor (identified by its ECHO BCM line) a scenario says what the echo
// does after each trigger's falling edge. A changed scenario applies from the
// next trigger on; an echo already in flight keeps its timing (StuckHigh
// applies at once, as a wiring fault would):
//   Echo       ECHO HIGH for [riseDelay, riseDelay + width) after the trigger
//   NoEcho     ECHO stays LOW
//   StuckHigh  ECHO is HIGH all the time, even before triggering
//
// It also records every trigger pulse (start, width, which sensor) and counts
// "overlaps": a trigger that starts while any sensor's echo is still in
// flight, which on real hardware risks crosstalk.
//
// GPIO read/write failures are simulated with MockGpioBackend::failReadOf /
// failWriteOf. Construct after the backend and clock; destroy before them
// (declare it after them). Not copyable or movable: the backend holds
// callbacks that point at it.

#include "payirbot/MockClock.h"
#include "payirbot/MockGpioBackend.h"

#include <chrono>
#include <cstddef>
#include <map>
#include <optional>
#include <vector>

namespace payirbot {

struct EchoScenario {
    enum class Kind { Echo, NoEcho, StuckHigh };

    Kind kind = Kind::NoEcho;
    std::chrono::nanoseconds riseDelay{0};
    std::chrono::nanoseconds width{0};

    static EchoScenario echo(std::chrono::nanoseconds riseDelay, std::chrono::nanoseconds width);
    // Echo whose width corresponds to `distanceCm` at `speedOfSoundMps`.
    static EchoScenario forDistance(double distanceCm, double speedOfSoundMps = 343.0,
                                    std::chrono::nanoseconds riseDelay = std::chrono::microseconds(450));
    static EchoScenario noEcho();
    static EchoScenario stuckHigh();
};

class MockUltrasonicEcho {
public:
    struct TriggerPulse {
        unsigned trigLine;
        std::chrono::nanoseconds start;
        std::chrono::nanoseconds width;
    };

    MockUltrasonicEcho(MockGpioBackend& gpio, MockClock& clock);
    ~MockUltrasonicEcho();

    MockUltrasonicEcho(const MockUltrasonicEcho&) = delete;
    MockUltrasonicEcho& operator=(const MockUltrasonicEcho&) = delete;
    MockUltrasonicEcho(MockUltrasonicEcho&&) = delete;
    MockUltrasonicEcho& operator=(MockUltrasonicEcho&&) = delete;

    void addSensor(unsigned trigLine, unsigned echoLine, EchoScenario scenario = EchoScenario::noEcho());
    void setScenario(unsigned echoLine, EchoScenario scenario);

    const std::vector<TriggerPulse>& triggers() const { return triggers_; }
    std::size_t triggerCount(unsigned trigLine) const;
    std::size_t overlapCount() const { return overlaps_; }

private:
    struct Sensor {
        unsigned trigLine;
        unsigned echoLine;
        EchoScenario scenario;                   // applies to the next trigger
        std::optional<EchoScenario> inFlight;    // scenario of the last trigger
        std::optional<std::chrono::nanoseconds> trigRise;    // TRIG currently HIGH since
        std::optional<std::chrono::nanoseconds> triggerEnd;  // last TRIG falling edge
    };

    void onWrite(unsigned line, Level level);
    Level echoLevel(const Sensor& sensor) const;
    bool echoInFlight(const Sensor& sensor, std::chrono::nanoseconds t) const;

    MockGpioBackend& gpio_;
    MockClock& clock_;
    std::map<unsigned, Sensor> sensors_;  // by echo line
    std::vector<TriggerPulse> triggers_;
    std::size_t overlaps_ = 0;
};

}  // namespace payirbot

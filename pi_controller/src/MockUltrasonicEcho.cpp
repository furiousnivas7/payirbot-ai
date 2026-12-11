#include "payirbot/MockUltrasonicEcho.h"

#include <stdexcept>

namespace payirbot {

using std::chrono::nanoseconds;

EchoScenario EchoScenario::echo(nanoseconds riseDelay, nanoseconds width) {
    if (riseDelay < nanoseconds::zero() || width <= nanoseconds::zero()) {
        throw std::invalid_argument("EchoScenario::echo: need riseDelay >= 0 and width > 0");
    }
    EchoScenario s;
    s.kind = Kind::Echo;
    s.riseDelay = riseDelay;
    s.width = width;
    return s;
}

EchoScenario EchoScenario::forDistance(double distanceCm, double speedOfSoundMps, nanoseconds riseDelay) {
    const double seconds = 2.0 * (distanceCm / 100.0) / speedOfSoundMps;
    return echo(riseDelay, std::chrono::duration_cast<nanoseconds>(std::chrono::duration<double>(seconds)));
}

EchoScenario EchoScenario::noEcho() {
    return EchoScenario{};
}

EchoScenario EchoScenario::stuckHigh() {
    EchoScenario s;
    s.kind = Kind::StuckHigh;
    return s;
}

MockUltrasonicEcho::MockUltrasonicEcho(MockGpioBackend& gpio, MockClock& clock) : gpio_(gpio), clock_(clock) {
    gpio_.setWriteObserver([this](unsigned line, Level level) { onWrite(line, level); });
}

MockUltrasonicEcho::~MockUltrasonicEcho() {
    gpio_.setWriteObserver(nullptr);
    for (const auto& entry : sensors_) {
        gpio_.clearInputProvider(entry.first);
    }
}

void MockUltrasonicEcho::addSensor(unsigned trigLine, unsigned echoLine, EchoScenario scenario) {
    if (sensors_.count(echoLine) != 0) {
        throw std::invalid_argument("MockUltrasonicEcho: echo line already registered");
    }
    sensors_[echoLine] = Sensor{trigLine, echoLine, scenario, std::nullopt, std::nullopt, std::nullopt};
    gpio_.setInputProvider(echoLine, [this, echoLine] { return echoLevel(sensors_.at(echoLine)); });
}

void MockUltrasonicEcho::setScenario(unsigned echoLine, EchoScenario scenario) {
    sensors_.at(echoLine).scenario = scenario;
}

std::size_t MockUltrasonicEcho::triggerCount(unsigned trigLine) const {
    std::size_t count = 0;
    for (const TriggerPulse& p : triggers_) {
        count += (p.trigLine == trigLine) ? 1u : 0u;
    }
    return count;
}

bool MockUltrasonicEcho::echoInFlight(const Sensor& sensor, nanoseconds t) const {
    // A StuckHigh line is a fault, not a ping our timing caused.
    if (!sensor.inFlight || sensor.inFlight->kind != EchoScenario::Kind::Echo || !sensor.triggerEnd) {
        return false;
    }
    return t < *sensor.triggerEnd + sensor.inFlight->riseDelay + sensor.inFlight->width;
}

Level MockUltrasonicEcho::echoLevel(const Sensor& sensor) const {
    if (sensor.scenario.kind == EchoScenario::Kind::StuckHigh) {
        return Level::High;
    }
    if (!sensor.inFlight || sensor.inFlight->kind != EchoScenario::Kind::Echo || !sensor.triggerEnd ||
        sensor.trigRise) {
        return Level::Low;  // never triggered, no echo, or a new trigger is in progress
    }
    const nanoseconds dt = clock_.peekNow() - *sensor.triggerEnd;
    const EchoScenario& e = *sensor.inFlight;
    return (dt >= e.riseDelay && dt < e.riseDelay + e.width) ? Level::High : Level::Low;
}

void MockUltrasonicEcho::onWrite(unsigned line, Level level) {
    const nanoseconds t = clock_.peekNow();
    for (auto& entry : sensors_) {
        Sensor& sensor = entry.second;
        if (sensor.trigLine != line) {
            continue;
        }
        if (level == Level::High && !sensor.trigRise) {
            for (const auto& other : sensors_) {
                if (echoInFlight(other.second, t)) {
                    ++overlaps_;
                    break;
                }
            }
            sensor.trigRise = t;
        } else if (level == Level::Low && sensor.trigRise) {
            triggers_.push_back({line, *sensor.trigRise, t - *sensor.trigRise});
            sensor.triggerEnd = t;
            sensor.inFlight = sensor.scenario;
            sensor.trigRise.reset();
        }
    }
}

}  // namespace payirbot

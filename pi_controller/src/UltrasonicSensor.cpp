#include "payirbot/UltrasonicSensor.h"

#include <cmath>
#include <exception>
#include <sstream>

namespace payirbot {

namespace {

using std::chrono::duration;
using std::chrono::duration_cast;
using std::chrono::nanoseconds;

constexpr double kMinPlausibleSpeedMps = 300.0;  // about -50 C
constexpr double kMaxPlausibleSpeedMps = 380.0;  // about +85 C
constexpr std::chrono::microseconds kMaxTriggerPulse{1000};
constexpr std::chrono::microseconds kMaxEchoTimeout{100000};

bool isTrig(PinRole role) {
    return role == PinRole::UltrasonicLeftTrig || role == PinRole::UltrasonicRightTrig;
}

bool isEcho(PinRole role) {
    return role == PinRole::UltrasonicLeftEcho || role == PinRole::UltrasonicRightEcho;
}

bool sameSide(PinRole trig, PinRole echo) {
    return (trig == PinRole::UltrasonicLeftTrig && echo == PinRole::UltrasonicLeftEcho) ||
           (trig == PinRole::UltrasonicRightTrig && echo == PinRole::UltrasonicRightEcho);
}

std::string fmt(double value) {
    std::ostringstream out;
    out.precision(1);
    out << std::fixed << value;
    return out.str();
}

std::string us(nanoseconds value) {
    return std::to_string(duration_cast<std::chrono::microseconds>(value).count()) + " us";
}

}  // namespace

UltrasonicConfig leftUltrasonicConfig() {
    UltrasonicConfig c;
    c.trig = PinRole::UltrasonicLeftTrig;
    c.echo = PinRole::UltrasonicLeftEcho;
    return c;
}

UltrasonicConfig rightUltrasonicConfig() {
    UltrasonicConfig c;
    c.trig = PinRole::UltrasonicRightTrig;
    c.echo = PinRole::UltrasonicRightEcho;
    return c;
}

void validateUltrasonicConfig(const UltrasonicConfig& c) {
    if (!isTrig(c.trig)) {
        throw UltrasonicConfigError(std::string("trig must be an ultrasonic TRIG pin, got ") +
                                    pinFor(c.trig).name);
    }
    if (!isEcho(c.echo)) {
        throw UltrasonicConfigError(std::string("echo must be an ultrasonic ECHO pin, got ") +
                                    pinFor(c.echo).name);
    }
    if (!sameSide(c.trig, c.echo)) {
        throw UltrasonicConfigError(std::string("trig and echo belong to different sensors: ") +
                                    pinFor(c.trig).name + " / " + pinFor(c.echo).name);
    }
    if (c.triggerPulse < std::chrono::microseconds(10) || c.triggerPulse > kMaxTriggerPulse) {
        throw UltrasonicConfigError("triggerPulse must be 10..1000 us");
    }
    if (!std::isfinite(c.speedOfSoundMps) || c.speedOfSoundMps < kMinPlausibleSpeedMps ||
        c.speedOfSoundMps > kMaxPlausibleSpeedMps) {
        throw UltrasonicConfigError("speedOfSoundMps must be 300..380");
    }
    if (!std::isfinite(c.minDistanceCm) || !std::isfinite(c.maxDistanceCm) || c.minDistanceCm <= 0.0 ||
        c.maxDistanceCm <= c.minDistanceCm) {
        throw UltrasonicConfigError("need 0 < minDistanceCm < maxDistanceCm (finite)");
    }
    if (c.echoStartTimeout <= std::chrono::microseconds(0) || c.echoStartTimeout > kMaxEchoTimeout) {
        throw UltrasonicConfigError("echoStartTimeout must be 1..100000 us");
    }
    if (c.echoTimeout > kMaxEchoTimeout) {
        throw UltrasonicConfigError("echoTimeout must be at most 100000 us");
    }
    // The echo window must be long enough for the farthest valid distance,
    // otherwise valid far readings would be reported as timeouts.
    const double roundTripSeconds = 2.0 * (c.maxDistanceCm / 100.0) / c.speedOfSoundMps;
    const double timeoutSeconds = duration<double>(c.echoTimeout).count();
    if (timeoutSeconds < roundTripSeconds) {
        throw UltrasonicConfigError("echoTimeout (" + us(c.echoTimeout) +
                                    ") is shorter than the echo for maxDistanceCm (" +
                                    fmt(roundTripSeconds * 1e6) + " us)");
    }
    if (c.pollInterval < std::chrono::microseconds(0) || c.pollInterval >= c.echoStartTimeout) {
        throw UltrasonicConfigError("pollInterval must be >= 0 and shorter than echoStartTimeout");
    }
}

const char* toString(UltrasonicStatus status) noexcept {
    switch (status) {
        case UltrasonicStatus::Valid: return "Valid";
        case UltrasonicStatus::TooClose: return "TooClose";
        case UltrasonicStatus::OutOfRange: return "OutOfRange";
        case UltrasonicStatus::NoEcho: return "NoEcho";
        case UltrasonicStatus::EchoTimeout: return "EchoTimeout";
        case UltrasonicStatus::StuckHigh: return "StuckHigh";
        case UltrasonicStatus::GpioFailure: return "GpioFailure";
    }
    return "Unknown";
}

UltrasonicSensor::UltrasonicSensor(GPIOManager& gpio, IClock& clock, UltrasonicConfig config)
    : gpio_(gpio), clock_(clock), config_(config) {
    validateUltrasonicConfig(config_);
}

const char* UltrasonicSensor::name() const {
    return config_.trig == PinRole::UltrasonicLeftTrig ? "US_LEFT" : "US_RIGHT";
}

nanoseconds UltrasonicSensor::echoDurationFor(double distanceCm) const {
    const double seconds = 2.0 * (distanceCm / 100.0) / config_.speedOfSoundMps;
    return duration_cast<nanoseconds>(duration<double>(seconds));
}

double UltrasonicSensor::distanceForEcho(nanoseconds echoDuration) const {
    return duration<double>(echoDuration).count() * config_.speedOfSoundMps * 100.0 / 2.0;
}

void UltrasonicSensor::pollPause() {
    if (config_.pollInterval > std::chrono::microseconds(0)) {
        clock_.sleepFor(config_.pollInterval);
    }
}

UltrasonicMeasurement UltrasonicSensor::measure() noexcept {
    try {
        return measureOrThrow();
    } catch (const std::exception& e) {
        UltrasonicMeasurement m;
        m.status = UltrasonicStatus::GpioFailure;
        m.detail = std::string(name()) + ": " + e.what();
        try {
            gpio_.setOutput(config_.trig, Level::Low);
        } catch (const std::exception& again) {
            m.detail += "; could not drive TRIG LOW: ";
            m.detail += again.what();
        }
        return m;
    } catch (...) {
        UltrasonicMeasurement m;
        m.status = UltrasonicStatus::GpioFailure;
        m.detail = std::string(name()) + ": unknown error";
        return m;
    }
}

UltrasonicMeasurement UltrasonicSensor::measureOrThrow() {
    UltrasonicMeasurement m;
    const std::string label = name();

    gpio_.setOutput(config_.trig, Level::Low);
    if (gpio_.readInput(config_.echo) == Level::High) {
        m.status = UltrasonicStatus::StuckHigh;
        m.detail = label + ": ECHO HIGH before trigger (fault, or previous ping still ringing)";
        return m;
    }

    gpio_.setOutput(config_.trig, Level::High);
    clock_.sleepFor(config_.triggerPulse);
    gpio_.setOutput(config_.trig, Level::Low);
    const nanoseconds triggerEnd = clock_.now();

    nanoseconds rise{0};
    while (true) {
        const bool high = gpio_.readInput(config_.echo) == Level::High;
        const nanoseconds t = clock_.now();
        if (high) {
            rise = t;
            break;
        }
        if (t - triggerEnd >= config_.echoStartTimeout) {
            m.status = UltrasonicStatus::NoEcho;
            m.detail = label + ": no echo within " + us(config_.echoStartTimeout);
            return m;
        }
        pollPause();
    }
    m.echoDelay = rise - triggerEnd;

    nanoseconds fall{0};
    while (true) {
        const bool high = gpio_.readInput(config_.echo) == Level::High;
        const nanoseconds t = clock_.now();
        if (!high) {
            fall = t;
            break;
        }
        if (t - rise >= config_.echoTimeout) {
            m.status = UltrasonicStatus::EchoTimeout;
            m.echoDuration = t - rise;
            m.detail = label + ": ECHO still HIGH after " + us(config_.echoTimeout) +
                       " (nothing in range, or sensor fault)";
            return m;
        }
        pollPause();
    }

    m.echoDuration = fall - rise;
    const double cm = distanceForEcho(m.echoDuration);
    m.rawDistanceCm = cm;
    if (cm < config_.minDistanceCm) {
        m.status = UltrasonicStatus::TooClose;
        m.detail = label + ": " + fmt(cm) + " cm is below the minimum " + fmt(config_.minDistanceCm) + " cm";
    } else if (cm > config_.maxDistanceCm) {
        m.status = UltrasonicStatus::OutOfRange;
        m.detail = label + ": " + fmt(cm) + " cm is beyond the maximum " + fmt(config_.maxDistanceCm) + " cm";
    } else {
        m.status = UltrasonicStatus::Valid;
        m.distanceCm = cm;
        m.detail = label + ": " + fmt(cm) + " cm";
    }
    return m;
}

}  // namespace payirbot

#pragma once
// One HC-SR04 ultrasonic sensor, read through GPIOManager (the single GPIO
// owner) and timed through an injectable IClock.
//
// Measurement sequence (measure()):
//   1. If ECHO is already HIGH, report StuckHigh and do NOT trigger: a HIGH
//      echo before triggering means a fault or a previous ping still ringing.
//   2. TRIG LOW -> HIGH, hold for triggerPulse (datasheet minimum 10 us),
//      then LOW. The sensor starts its burst on the falling edge.
//   3. Poll ECHO for the rising edge, up to echoStartTimeout  -> else NoEcho.
//   4. Poll ECHO for the falling edge, up to echoTimeout       -> else EchoTimeout.
//   5. distance_cm = echo_seconds * speedOfSound_m_s * 100 / 2.
//   6. Outside [minDistanceCm, maxDistanceCm] -> TooClose / OutOfRange.
//
// Only status Valid carries a usable distance. Every other status means
// "unknown": callers must never treat it as a clear path.
//
// Blocking: measure() blocks the calling thread for up to
//   triggerPulse + echoStartTimeout + echoTimeout  (about 35 ms by default),
// longer if the clock's sleep overshoots. It must not run on a thread that
// also has to react quickly (e.g. the line-following loop).
//
// measure() never throws: GPIO errors become status GpioFailure, and TRIG is
// driven LOW again on every exit path that can still reach it.

#include "payirbot/Clock.h"
#include "payirbot/GPIOManager.h"
#include "payirbot/PinMap.h"

#include <chrono>
#include <optional>
#include <stdexcept>
#include <string>

namespace payirbot {

class UltrasonicConfigError : public std::invalid_argument {
public:
    using std::invalid_argument::invalid_argument;
};

struct UltrasonicConfig {
    PinRole trig = PinRole::UltrasonicLeftTrig;
    PinRole echo = PinRole::UltrasonicLeftEcho;

    std::chrono::microseconds triggerPulse{10};       // HC-SR04 datasheet minimum
    std::chrono::microseconds echoStartTimeout{5000}; // trigger end -> ECHO rises
    std::chrono::microseconds echoTimeout{30000};     // max ECHO HIGH duration
    std::chrono::microseconds pollInterval{0};        // 0 = busy-poll (best timing)

    double minDistanceCm = 2.0;    // datasheet minimum range
    double maxDistanceCm = 400.0;  // datasheet maximum range
    double speedOfSoundMps = 343.0;  // dry air, about 20 C
};

UltrasonicConfig leftUltrasonicConfig();
UltrasonicConfig rightUltrasonicConfig();

// Throws UltrasonicConfigError describing the first problem found.
void validateUltrasonicConfig(const UltrasonicConfig& config);

enum class UltrasonicStatus {
    Valid,        // distance within [min, max]
    TooClose,     // echo shorter than minDistanceCm (unreliable)
    OutOfRange,   // echo longer than maxDistanceCm (unreliable)
    NoEcho,       // ECHO never rose after the trigger
    EchoTimeout,  // ECHO rose but did not fall within echoTimeout
    StuckHigh,    // ECHO already HIGH before triggering
    GpioFailure,  // a GPIO read or write failed
};

const char* toString(UltrasonicStatus status) noexcept;

struct UltrasonicMeasurement {
    UltrasonicStatus status = UltrasonicStatus::GpioFailure;
    std::optional<double> distanceCm;     // set only when status == Valid
    std::optional<double> rawDistanceCm;  // computed distance, also for TooClose/OutOfRange
    std::chrono::nanoseconds echoDuration{0};  // rising -> falling edge
    std::chrono::nanoseconds echoDelay{0};     // trigger end -> rising edge
    std::string detail;                        // human-readable diagnostic

    bool isValid() const { return status == UltrasonicStatus::Valid; }
};

class UltrasonicSensor {
public:
    // Throws UltrasonicConfigError for an invalid config. gpio and clock must
    // outlive the sensor.
    UltrasonicSensor(GPIOManager& gpio, IClock& clock, UltrasonicConfig config);

    UltrasonicMeasurement measure() noexcept;

    // Echo duration that corresponds to `distanceCm` with this config.
    std::chrono::nanoseconds echoDurationFor(double distanceCm) const;
    double distanceForEcho(std::chrono::nanoseconds echoDuration) const;

    const UltrasonicConfig& config() const { return config_; }
    const char* name() const;

private:
    UltrasonicMeasurement measureOrThrow();
    void pollPause();

    GPIOManager& gpio_;
    IClock& clock_;
    UltrasonicConfig config_;
};

}  // namespace payirbot

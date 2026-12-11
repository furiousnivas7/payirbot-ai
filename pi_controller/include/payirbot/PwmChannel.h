#pragma once
// Abstract PWM output channel (e.g. TB6612 PWMA / PWMB).
//
// Independent of how PWM is produced on the Pi (hardware PWM via the kernel,
// a GPIO library's PWM, or DMA-timed PWM). That choice waits for the Raspberry
// Pi diagnostics; only MockPwmChannel exists today.
//
// Contract for every implementation:
//   - duty cycle is a fraction in [0.0, 1.0]; anything else (including NaN
//     and infinity) is rejected with PwmError and leaves the channel unchanged
//   - frequency is in Hz and must be > 0; implementations may reject
//     frequencies they cannot produce
//   - a new channel starts at duty 0

#include <stdexcept>
#include <string>

namespace payirbot {

class PwmError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

class IPwmChannel {
public:
    virtual ~IPwmChannel() = default;

    virtual std::string name() const = 0;

    virtual void setFrequencyHz(unsigned frequencyHz) = 0;
    virtual unsigned frequencyHz() const = 0;

    virtual void setDutyCycle(double fraction) = 0;
    virtual double dutyCycle() const = 0;
};

}  // namespace payirbot

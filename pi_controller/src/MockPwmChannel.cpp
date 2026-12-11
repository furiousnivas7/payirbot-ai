#include "payirbot/MockPwmChannel.h"

#include <cmath>

namespace payirbot {

void MockPwmChannel::setFrequencyHz(unsigned frequencyHz) {
    if (frequencyHz == 0 || frequencyHz > kMaxFrequencyHz) {
        throw PwmError(name_ + ": frequency " + std::to_string(frequencyHz) + " Hz is out of range (1-" +
                       std::to_string(kMaxFrequencyHz) + ")");
    }
    frequencyHz_ = frequencyHz;
}

void MockPwmChannel::setDutyCycle(double fraction) {
    if (!std::isfinite(fraction) || fraction < 0.0 || fraction > 1.0) {
        throw PwmError(name_ + ": duty cycle must be in [0, 1]");
    }
    if (failDutyWrites_ > 0) {
        --failDutyWrites_;
        throw PwmError(name_ + ": simulated duty-cycle failure");
    }
    duty_ = fraction;
    everNonZero_ = everNonZero_ || fraction > 0.0;
    if (recordHistory_) {
        dutyHistory_.push_back(fraction);
    }
}

}  // namespace payirbot

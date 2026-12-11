#pragma once
// In-memory PWM channel for development machines and unit tests.
// Produces no signal. Records every change so tests can inspect history.

#include "payirbot/PwmChannel.h"

#include <string>
#include <vector>

namespace payirbot {

class MockPwmChannel final : public IPwmChannel {
public:
    static constexpr unsigned kMaxFrequencyHz = 100000;  // TB6612FNG datasheet limit

    explicit MockPwmChannel(std::string channelName) : name_(std::move(channelName)) {}

    std::string name() const override { return name_; }

    void setFrequencyHz(unsigned frequencyHz) override;
    unsigned frequencyHz() const override { return frequencyHz_; }

    void setDutyCycle(double fraction) override;
    double dutyCycle() const override { return duty_; }

    // ── Test controls ──
    void failNextDutyWrites(int count) { failDutyWrites_ = count; }
    // Phase 7: off for long-running processes (the history grows per write).
    // wasEverNonZero() is tracked either way.
    void setHistoryRecording(bool enabled) { recordHistory_ = enabled; }

    // ── Inspection ──
    const std::vector<double>& dutyHistory() const { return dutyHistory_; }
    bool wasEverNonZero() const { return everNonZero_; }

private:
    std::string name_;
    unsigned frequencyHz_ = 0;   // 0 = not configured yet
    double duty_ = 0.0;
    bool everNonZero_ = false;
    int failDutyWrites_ = 0;
    std::vector<double> dutyHistory_;
    bool recordHistory_ = true;
};

}  // namespace payirbot

#include "payirbot/MockGpioBackend.h"

namespace payirbot {

namespace {
std::string lineText(unsigned line) {
    return "BCM " + std::to_string(line);
}
}  // namespace

void MockGpioBackend::claimOutput(unsigned line, Level initial, const std::string& consumer) {
    if (busy_.count(line) != 0 || (lines_.count(line) != 0 && lines_[line].claimed)) {
        throw GpioBusyError(lineText(line) + " is already in use");
    }
    if (failClaim_.count(line) != 0) {
        throw GpioError("simulated failure claiming " + lineText(line));
    }
    LineState state;
    state.claimed = true;
    state.output = true;
    state.level = initial;
    state.consumer = consumer;
    state.everHigh = (initial == Level::High);
    lines_[line] = state;
    if (recordEvents_) events_.push_back({Op::ClaimOutput, line, initial});
}

void MockGpioBackend::claimInput(unsigned line, Bias bias, const std::string& consumer) {
    if (busy_.count(line) != 0 || (lines_.count(line) != 0 && lines_[line].claimed)) {
        throw GpioBusyError(lineText(line) + " is already in use");
    }
    if (failClaim_.count(line) != 0) {
        throw GpioError("simulated failure claiming " + lineText(line));
    }
    LineState state;
    state.claimed = true;
    state.output = false;
    state.bias = bias;
    state.consumer = consumer;
    lines_[line] = state;
    if (recordEvents_) events_.push_back({Op::ClaimInput, line, Level::Low});
}

MockGpioBackend::LineState& MockGpioBackend::claimedLine(unsigned line, const char* operation) {
    auto it = lines_.find(line);
    if (it == lines_.end() || !it->second.claimed) {
        throw GpioError(std::string(operation) + " on unclaimed " + lineText(line));
    }
    return it->second;
}

void MockGpioBackend::write(unsigned line, Level level) {
    LineState& state = claimedLine(line, "write");
    if (!state.output) {
        throw GpioError("write to input " + lineText(line));
    }
    if (failWrite_.count(line) != 0) {
        throw GpioError("simulated failure writing " + lineText(line));
    }
    state.level = level;
    state.everHigh = state.everHigh || level == Level::High;
    if (recordEvents_) events_.push_back({Op::Write, line, level});
    if (writeObserver_) {
        writeObserver_(line, level);
    }
}

Level MockGpioBackend::read(unsigned line) {
    LineState& state = claimedLine(line, "read");
    if (failRead_.count(line) != 0) {
        throw GpioError("simulated failure reading " + lineText(line));
    }
    if (recordEvents_) events_.push_back({Op::Read, line, Level::Low});
    if (state.output) {
        return state.level;
    }
    auto provider = inputProviders_.find(line);
    if (provider != inputProviders_.end()) {
        return provider->second();
    }
    auto it = inputLevels_.find(line);
    return it == inputLevels_.end() ? Level::Low : it->second;
}

void MockGpioBackend::release(unsigned line) {
    LineState& state = claimedLine(line, "release");
    state.claimed = false;
    if (recordEvents_) events_.push_back({Op::Release, line, state.level});
}

bool MockGpioBackend::isClaimed(unsigned line) const {
    auto it = lines_.find(line);
    return it != lines_.end() && it->second.claimed;
}

bool MockGpioBackend::isOutput(unsigned line) const {
    auto it = lines_.find(line);
    return it != lines_.end() && it->second.output;
}

Level MockGpioBackend::levelOf(unsigned line) const {
    auto it = lines_.find(line);
    return it == lines_.end() ? Level::Low : it->second.level;
}

bool MockGpioBackend::wasEverHigh(unsigned line) const {
    auto it = lines_.find(line);
    return it != lines_.end() && it->second.everHigh;
}

std::size_t MockGpioBackend::claimedCount() const {
    std::size_t count = 0;
    for (const auto& entry : lines_) {
        count += entry.second.claimed ? 1U : 0U;
    }
    return count;
}

}  // namespace payirbot

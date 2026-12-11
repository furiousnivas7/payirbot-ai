#pragma once
// In-memory GPIO backend for development machines and unit tests.
// Touches no hardware. Records every operation so tests can check order and
// whether any line was ever driven HIGH.

#include "payirbot/GpioBackend.h"

#include <functional>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace payirbot {

class MockGpioBackend final : public IGpioBackend {
public:
    enum class Op { ClaimOutput, ClaimInput, Write, Read, Release };

    struct Event {
        Op op;
        unsigned line;
        Level level;  // initial/written level; Low for other operations
    };

    struct LineState {
        bool claimed = false;
        bool output = false;
        Level level = Level::Low;
        Bias bias = Bias::Unchanged;
        std::string consumer;
        bool everHigh = false;
    };

    std::string name() const override { return "mock"; }

    void claimOutput(unsigned line, Level initial, const std::string& consumer) override;
    void claimInput(unsigned line, Bias bias, const std::string& consumer) override;
    void write(unsigned line, Level level) override;
    Level read(unsigned line) override;
    void release(unsigned line) override;

    // ── Test controls ──
    void markBusy(unsigned line) { busy_.insert(line); }      // owned by another process
    void failClaimOf(unsigned line) { failClaim_.insert(line); }
    void failWriteOf(unsigned line) { failWrite_.insert(line); }
    void failReadOf(unsigned line) { failRead_.insert(line); }
    void setInputLevel(unsigned line, Level level) { inputLevels_[line] = level; }

    // Phase 4: time-varying inputs and write observation, used to simulate
    // HC-SR04 echo timing. A provider overrides setInputLevel for its line.
    // The observer sees each successful write after it has been applied.
    using InputProvider = std::function<Level()>;
    using WriteObserver = std::function<void(unsigned line, Level level)>;
    void setInputProvider(unsigned line, InputProvider provider) { inputProviders_[line] = std::move(provider); }
    void clearInputProvider(unsigned line) { inputProviders_.erase(line); }
    void setWriteObserver(WriteObserver observer) { writeObserver_ = std::move(observer); }

    // Phase 7: the event log grows with every read (ultrasonic echo polling
    // reads thousands of times per second), so a long-running process must
    // turn it off. Line state (levels, everHigh, claims) is always tracked.
    void setEventRecording(bool enabled) { recordEvents_ = enabled; }

    // ── Inspection ──
    bool isClaimed(unsigned line) const;
    bool isOutput(unsigned line) const;
    Level levelOf(unsigned line) const;
    bool wasEverHigh(unsigned line) const;
    const std::vector<Event>& events() const { return events_; }
    std::size_t claimedCount() const;

private:
    LineState& claimedLine(unsigned line, const char* operation);

    std::map<unsigned, LineState> lines_;
    std::map<unsigned, Level> inputLevels_;
    std::map<unsigned, InputProvider> inputProviders_;
    WriteObserver writeObserver_;
    std::set<unsigned> busy_;
    std::set<unsigned> failClaim_;
    std::set<unsigned> failWrite_;
    std::set<unsigned> failRead_;
    std::vector<Event> events_;
    bool recordEvents_ = true;
};

}  // namespace payirbot

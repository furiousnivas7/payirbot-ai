#pragma once
// Phase 7.1 (F6): logging that never blocks the caller.
//
// The controller used to write each event to an std::ostream while holding
// its mutex. If the output stopped accepting data (a paused terminal, a full
// pipe, a stalled log reader) that write blocked with the mutex held, and an
// EMERGENCY_STOP then waited for the mutex.
//
// AsyncLineLog hands lines to its own writer thread through a bounded queue:
//   - append() never touches the output and never waits for it. It takes
//     only the queue's own short lock.
//   - When the queue is full, new lines are dropped and counted; a
//     "[log] N line(s) dropped" note is written once output resumes.
//   - stop(maxWait) drains what it can within maxWait. If the output is still
//     blocked, the writer thread is detached (it holds its own shared state),
//     so a blocked output can never hang shutdown. The stream must then
//     outlive the process (std::cout does).
//
// stream() is a convenience std::ostream that turns each complete line
// written to it into append(). It is NOT thread-safe: use it from one thread.

#include <chrono>
#include <cstddef>
#include <memory>
#include <ostream>
#include <streambuf>
#include <string>
#include <thread>

namespace payirbot {

// Where the controller sends its log lines. Implementations must not block.
class ILineLog {
public:
    virtual ~ILineLog() = default;
    virtual void append(std::string line) noexcept = 0;
};

class AsyncLineLog final : public ILineLog {
public:
    static constexpr std::size_t kDefaultCapacity = 256;

    explicit AsyncLineLog(std::ostream& out, std::size_t capacity = kDefaultCapacity);
    ~AsyncLineLog() override;  // stop(1 s)

    AsyncLineLog(const AsyncLineLog&) = delete;
    AsyncLineLog& operator=(const AsyncLineLog&) = delete;

    void append(std::string line) noexcept override;

    // True if everything queued was written within maxWait. Idempotent.
    bool stop(std::chrono::milliseconds maxWait = std::chrono::milliseconds(1000)) noexcept;

    std::size_t droppedTotal() const noexcept;
    std::ostream& stream() { return stream_; }

private:
    struct State;

    class LineBuf final : public std::streambuf {
    public:
        explicit LineBuf(AsyncLineLog& log) : log_(log) {}

    protected:
        int_type overflow(int_type ch) override;

    private:
        AsyncLineLog& log_;
        std::string pending_;
    };

    std::shared_ptr<State> state_;
    std::thread writer_;
    LineBuf buf_{*this};
    std::ostream stream_{&buf_};
};

}  // namespace payirbot

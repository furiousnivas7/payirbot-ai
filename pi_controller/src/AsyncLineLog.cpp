#include "payirbot/AsyncLineLog.h"

#include <condition_variable>
#include <deque>
#include <mutex>
#include <utility>
#include <vector>

namespace payirbot {

struct AsyncLineLog::State {
    State(std::ostream& o, std::size_t cap) : out(o), capacity(cap) {}

    std::ostream& out;
    const std::size_t capacity;
    std::mutex mutex;
    std::condition_variable wake;  // writer: lines queued, or stopping
    std::condition_variable done;  // stop(): the writer has finished
    std::deque<std::string> queue;
    std::size_t droppedPending = 0;  // not yet reported in the output
    std::size_t droppedTotal = 0;
    bool stopping = false;
    bool finished = false;
};

AsyncLineLog::AsyncLineLog(std::ostream& out, std::size_t capacity)
    : state_(std::make_shared<State>(out, capacity == 0 ? 1 : capacity)) {
    // The thread owns a reference to the state, so it may safely outlive
    // this object (see stop()).
    writer_ = std::thread([state = state_] {
        std::unique_lock<std::mutex> lock(state->mutex);
        while (true) {
            state->wake.wait(lock, [&] { return state->stopping || !state->queue.empty(); });
            if (state->queue.empty() && state->droppedPending == 0) {
                if (state->stopping) {
                    break;
                }
                continue;
            }
            std::vector<std::string> batch(std::make_move_iterator(state->queue.begin()),
                                           std::make_move_iterator(state->queue.end()));
            state->queue.clear();
            const std::size_t dropped = state->droppedPending;
            state->droppedPending = 0;
            lock.unlock();  // the output may block: never while holding the queue lock
            try {
                for (const std::string& line : batch) {
                    state->out << line << '\n';
                }
                if (dropped != 0) {
                    state->out << "[log] " << dropped << " line(s) dropped (output was blocked or too slow)\n";
                }
                state->out.flush();
            } catch (...) {
                // logging must never take anything else down
            }
            lock.lock();
        }
        state->finished = true;
        state->done.notify_all();
    });
}

AsyncLineLog::~AsyncLineLog() {
    stop();
}

void AsyncLineLog::append(std::string line) noexcept {
    try {
        const std::lock_guard<std::mutex> lock(state_->mutex);
        if (state_->stopping) {
            return;
        }
        if (state_->queue.size() >= state_->capacity) {
            ++state_->droppedPending;
            ++state_->droppedTotal;
            return;
        }
        state_->queue.push_back(std::move(line));
        state_->wake.notify_one();
    } catch (...) {
        // out of memory or a lock failure: drop the line, never throw or block
    }
}

bool AsyncLineLog::stop(std::chrono::milliseconds maxWait) noexcept {
    if (!writer_.joinable()) {
        return true;
    }
    bool finished = false;
    try {
        std::unique_lock<std::mutex> lock(state_->mutex);
        state_->stopping = true;
        state_->wake.notify_one();
        finished = state_->done.wait_for(lock, maxWait, [&] { return state_->finished; });
    } catch (...) {
    }
    try {
        if (finished) {
            writer_.join();
        } else {
            writer_.detach();  // output still blocked: do not hang shutdown on it
        }
    } catch (...) {
    }
    return finished;
}

std::size_t AsyncLineLog::droppedTotal() const noexcept {
    try {
        const std::lock_guard<std::mutex> lock(state_->mutex);
        return state_->droppedTotal;
    } catch (...) {
        return 0;
    }
}

AsyncLineLog::LineBuf::int_type AsyncLineLog::LineBuf::overflow(int_type ch) {
    if (traits_type::eq_int_type(ch, traits_type::eof())) {
        return traits_type::not_eof(ch);
    }
    const char c = traits_type::to_char_type(ch);
    if (c == '\n') {
        log_.append(std::move(pending_));
        pending_.clear();
    } else {
        pending_.push_back(c);
    }
    return ch;
}

}  // namespace payirbot

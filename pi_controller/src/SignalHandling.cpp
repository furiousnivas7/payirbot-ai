#include "payirbot/SignalHandling.h"

#include <csignal>
#include <cstring>
#include <stdexcept>

#include <signal.h>

namespace payirbot {

namespace {

std::atomic<bool> gStopRequested{false};
static_assert(std::atomic<bool>::is_always_lock_free, "signal flag must be lock-free");

extern "C" void onStopSignal(int /*signal*/) {
    gStopRequested.store(true);
}

void install(int signalNumber) {
    struct sigaction action;
    std::memset(&action, 0, sizeof(action));
    action.sa_handler = onStopSignal;
    sigemptyset(&action.sa_mask);
    action.sa_flags = 0;  // no SA_RESTART: blocking calls wake up on a signal
    if (sigaction(signalNumber, &action, nullptr) != 0) {
        throw std::runtime_error("could not install signal handler");
    }
}

}  // namespace

void installStopSignalHandlers() {
    install(SIGINT);
    install(SIGTERM);
}

const std::atomic<bool>& stopRequested() {
    return gStopRequested;
}

void requestStop() noexcept {
    gStopRequested.store(true);
}

void clearStopRequestForTests() noexcept {
    gStopRequested.store(false);
}

}  // namespace payirbot

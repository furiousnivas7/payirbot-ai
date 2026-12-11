#pragma once
// SIGINT (Ctrl+C) and SIGTERM (kill, systemd stop) request a safe shutdown.
// The handler only sets a lock-free atomic flag; all GPIO work happens in the
// main loop, never inside the signal handler.

#include <atomic>

namespace payirbot {

void installStopSignalHandlers();
const std::atomic<bool>& stopRequested();
void requestStop() noexcept;
void clearStopRequestForTests() noexcept;

}  // namespace payirbot

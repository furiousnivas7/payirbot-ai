#pragma once
// Phase 6 runtime: wires GPIO, motors, sensors, the RobotController and the
// optional Unix-socket command server, and runs them until a stop request.
//
// Threads:
//   main thread  socket I/O (poll with a controlPeriod timeout) + step()
//   scan thread  RobotController::scanObstacles() back to back (each scan
//                blocks ~190 ms; the detector spaces the pings)
//   supervisor   RobotController::superviseControlLoop() every
//                supervisePeriod (Phase 7.1, F7): stops the motors if the main
//                thread stops calling step() while the robot is moving.
// The watchdog in step() catches a scan thread that stalls or dies.
//
// Output (Phase 7.1, F6): everything goes through an AsyncLineLog, so a
// blocked `out` (paused terminal, full pipe) can delay log lines but never a
// command, a control step, or the shutdown sequence.
//
// Timing is best effort: standard Linux scheduling gives no hard real-time
// guarantee. A stopped, crashed or starved process cannot stop its own
// motors; that needs the systemd watchdog and an STBY pull-down (hardware).
//
// Starts in IDLE with motor power locked (STBY LOW). Never starts moving on
// its own: movement needs a START command AND three consecutive clear scans.
//
// Under systemd (Phase 9): READY / WATCHDOG / STOPPING notifications, see
// RuntimeOptions::systemd. A stalled main loop, supervisor or scan thread
// stops the watchdog pings, so systemd kills and restarts the controller;
// the restarted process starts in IDLE with STBY LOW, like any start.
//
// Exit codes: 0 clean, 1 GPIO initialisation failed, 3 shutdown errors,
// 4 setup failed (motor driver, sensors, controller config or socket).

#include "payirbot/Clock.h"
#include "payirbot/GpioBackend.h"
#include "payirbot/LineSensorArray.h"
#include "payirbot/PwmChannel.h"
#include "payirbot/RobotController.h"
#include "payirbot/SystemdNotify.h"
#include "payirbot/TB6612MotorDriver.h"
#include "payirbot/UnixSocketServer.h"

#include <atomic>
#include <chrono>
#include <functional>
#include <optional>
#include <ostream>
#include <string>

namespace payirbot {

struct RuntimeOptions {
    std::optional<SocketServerConfig> socket;  // no socket: no remote commands
    std::optional<std::chrono::milliseconds> maxRunTime;
    std::chrono::milliseconds controlPeriod{20};
    RobotControllerConfig controller;
    MotorConfig motors;
    LineSensorConfig lineSensors;  // polarity must be set
    std::chrono::milliseconds supervisePeriod{20};    // loop-supervisor wake-up interval
    std::chrono::milliseconds superviseLockWait{50};  // max wait for the controller lock
    // Phase 9: set when running under systemd (main.cpp reads $NOTIFY_SOCKET).
    // READY=1 is sent once the command socket listens; WATCHDOG=1 every half
    // watchdog period, but only while the main loop runs AND the supervisor
    // and scan threads have each made progress within watchdogThreadLimit
    // (capped at half the watchdog period). STOPPING=1 when shutdown begins.
    std::optional<SystemdNotifyConfig> systemd;
    std::chrono::milliseconds watchdogThreadLimit{1000};
    // TEST HOOK ONLY (leave empty in production): runs on the main thread
    // after every control step. Tests use it to stall the main loop.
    std::function<void()> afterControlStep;
};

int runRobotRuntime(IGpioBackend& backend, IPwmChannel& leftPwm, IPwmChannel& rightPwm, IClock& clock,
                    const std::atomic<bool>& stop, const RuntimeOptions& options, std::ostream& out);

}  // namespace payirbot

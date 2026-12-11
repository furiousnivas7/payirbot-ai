# PayirBot Pi Controller (C++17)

Hardware controller for the PayirBot robot on a **Raspberry Pi 4** (Raspberry Pi
OS 64-bit). It will own the robot's physical GPIO: the TB6612FNG motor driver,
the five-channel IR line sensor, two HC-SR04 ultrasonic sensors and the camera
servo. Python keeps AI inference, the camera, the SQLite database and the
Streamlit dashboard, and will talk to this controller over a local Unix domain
socket using JSON.

> **Status: Phase 6 (controller integration, watchdog, socket protocol).** Only **mock** GPIO, PWM and
> timing backends exist. The controller touches no hardware, and motor power is
> locked: TB6612 STBY is never driven HIGH, and CMake refuses to configure a
> build that would allow it. No real GPIO library has been chosen
> yet: that waits for the Raspberry Pi diagnostics (libgpiod version, pigpio /
> lgpio availability, permissions, boot configuration).

## Architecture

```
 Python (src/)                              C++ (pi_controller/)
 ─────────────────────────────              ─────────────────────────────────────
 dashboard.py, inspection.py,               main.cpp ── ControllerLifecycle
 auto_scan.py, db.py                                        │
        │                                              GPIOManager  (RAII owner,
        │   Unix socket + JSON                              │        safety rules)
        └──────────(Phase 7)──────────────►            IGpioBackend (interface)
                                                       ├── MockGpioBackend  (Mac, tests)
                                                       └── real backend     (Pi, later)
```

Later phases add, on top of `GPIOManager`: the TB6612 motor driver, IR array and
line follower, ultrasonic sensors and obstacle safety lock, the servo, the
robot state machine and the command server.

### Layout

```
pi_controller/
├── CMakeLists.txt
├── include/payirbot/
│   ├── GpioBackend.h          IGpioBackend interface, Level, Bias, errors
│   ├── MockGpioBackend.h      in-memory backend that records every operation
│   ├── PinMap.h               approved BCM pin allocation
│   ├── GPIOManager.h          owns all lines, enforces the safety rules
│   ├── PwmChannel.h           IPwmChannel interface (frequency, duty cycle)
│   ├── MockPwmChannel.h       in-memory PWM channel that records duty history
│   ├── TB6612MotorDriver.h    left/right track control, e-stop, safe shutdown
│   ├── LineSensorArray.h      five-channel IR reading (polarity, order)
│   ├── LineFollower.h         line position -> suggested track speeds
│   ├── Clock.h                IClock interface (now, sleepFor)
│   ├── MockClock.h            deterministic test clock
│   ├── UltrasonicSensor.h     one HC-SR04: trigger, echo timing, distance
│   ├── ObstacleDetector.h     left + right sensors -> obstacle report
│   ├── ObstacleSafetyMonitor.h scans -> movement permission + safety events
│   ├── MockUltrasonicEcho.h   test-only HC-SR04 simulator (mock GPIO + clock)
│   ├── RobotController.h      central state machine: safety priority, watchdog
│   ├── Json.h                 minimal strict JSON parser / serializer
│   ├── RobotCommandProtocol.h JSON commands <-> RobotController
│   ├── UnixSocketServer.h     local Unix socket transport (0660, line framed)
│   ├── ControllerRuntime.h    control loop + scan thread + socket
│   ├── SteadyClock.h          IClock over std::chrono::steady_clock
│   ├── ControllerLifecycle.h  Phase 1 init -> READY -> safe shutdown (kept)
│   └── SignalHandling.h       SIGINT / SIGTERM -> stop flag
├── src/                       implementations + main.cpp
└── tests/                     unit tests (self-contained harness, no dependencies)
```

### Safety rules (enforced in code and covered by tests)

- **Safe claim order.** TB6612 **STBY is claimed first, LOW**, so the motor
  driver is disabled before any other line exists. Then PWM and direction
  lines, then the remaining outputs, then the inputs.
- **Outputs are claimed already LOW.** No line is ever briefly HIGH at startup.
- **No half-initialised state.** If any line cannot be claimed (busy, or
  another error), everything already claimed is driven LOW and released, and
  the error is reported.
- **One owner per line.** A line already in use (by another process or a
  second manager) is refused with `GpioBusyError`.
- **Motor power lock.** STBY cannot be driven HIGH unless the project is built
  with `-DPAYIRBOT_ALLOW_MOTOR_POWER=ON`. That stays **OFF** until the
  electrical setup (battery, TB6612 current limits, wiring) is verified.
- **Safe shutdown.** On exit, Ctrl+C (SIGINT) or `kill`/systemd (SIGTERM):
  STBY LOW first, then all outputs LOW, then every line released. Shutdown
  never throws and carries on past a failing line, reporting it.
- **No movement at startup.** The controller starts in IDLE and waits.

### TB6612 motor driver (Phase 2)

Left track = channel A (AO1/AO2, two motors in parallel); right track =
channel B (BO1/BO2, two motors in parallel).

| IN1 | IN2 | PWM | Result |
|---|---|---|---|
| HIGH | LOW | duty | forward |
| LOW | HIGH | duty | reverse |
| LOW | LOW | 0 | stop (coast), the safe state |

Short brake (IN1 = IN2 = HIGH) is never used.

- **Commands:** `forward`, `reverse`, `turnLeft` / `turnRight` (inner track at
  `turnInnerRatio` of the speed), `pivotLeft` / `pivotRight` (tracks in
  opposite directions), `setTrackSpeeds(left, right)` (signed, independent),
  `stop`, `emergencyStop`, `clearEmergencyStop`, `shutdown`.
- **Speeds** are fractions of full duty: `0.0` to `1.0` (signed `-1.0` to
  `1.0` for `setTrackSpeeds`). Values above `MotorConfig::maxSpeed` are
  clamped. NaN, infinity or out-of-range values are **rejected**: the motors
  are stopped, then `InvalidSpeedError` is thrown. Both track speeds are
  checked before any output changes.
- **Direction changes** go through zero duty with both inputs LOW first, so
  IN1 and IN2 are never HIGH together.
- **Inversion:** `MotorConfig::invertLeft` / `invertRight` swap IN1/IN2 for a
  track whose motors are wired the other way round.
- **Emergency stop** drives everything to the safe state and latches. Every
  movement command is refused until `clearEmergencyStop()`, which does **not**
  restart anything: a new explicit command is needed.
- **Any output failure** during a command stops the motors and reports
  `MotorDriverError`.
- **Shutdown** (also the destructor): STBY LOW, both PWM duties 0, all
  direction lines LOW. Run it before `GPIOManager` releases the lines.
- **STBY:** the driver only ever writes STBY LOW. With STBY LOW the TB6612
  outputs are disabled, so nothing can move even though direction and duty
  are being set. A compile-time check also fails the build if motor power is
  not locked.

| `MotorConfig` | Default | Meaning |
|---|---|---|
| `pwmFrequencyHz` | 1000 | Placeholder. The right value depends on the PWM backend chosen later (TB6612 allows up to 100 kHz). |
| `maxSpeed` | 1.0 | Speed limit in (0, 1] |
| `turnInnerRatio` | 0.5 | Inner-track speed share for gentle turns |
| `invertLeft` / `invertRight` | false | Swap a track's direction |

**PWM abstraction:** `IPwmChannel` (frequency, duty cycle in [0, 1], starts
at 0) is independent of how the Pi will produce PWM. Only `MockPwmChannel`
exists. In Phase 2 the PWMA/PWMB GPIO lines stay claimed by `GPIOManager`
and held LOW; when a real PWM backend is chosen, ownership of those two
lines moves to it.

### Pin allocation (BCM numbering)

| Signal | BCM | Physical | Direction |
|---|---:|---:|---|
| TB6612 STBY | 25 | 22 | output |
| TB6612 PWMA | 12 | 32 | output |
| TB6612 AIN1 | 23 | 16 | output |
| TB6612 AIN2 | 24 | 18 | output |
| TB6612 PWMB | 13 | 33 | output |
| TB6612 BIN1 | 27 | 13 | output |
| TB6612 BIN2 | 22 | 15 | output |
| IR S1 … S5 | 5, 6, 16, 20, 21 | 29, 31, 36, 38, 40 | input |
| Ultrasonic left TRIG / ECHO | 17 / 18 | 11 / 12 | output / input |
| Ultrasonic right TRIG / ECHO | 26 / 19 | 37 / 35 | output / input |
| Camera servo | 4 | 7 | output |

The tests check every assignment against the Pi 4 header layout, reject
duplicates, and keep reserved lines (GPIO 0, 1, 2, 3, 14, 15) unused.

⚠️ This allocation reuses every pin the legacy Python/ESP32 code uses
(`src/robot_gpio.py`). Never run the legacy dashboard GPIO code,
`robot_keyboard.py` or `test_plant_trigger.py` on a Pi wired for this
controller, and disconnect the ESP32 from these pins first.

### IR line sensor and line following (Phase 3)

**`LineSensorArray`** reads IR_S1 … IR_S5 through `GPIOManager` (it never
claims or writes a line) and returns a `LineReading`: five booleans in
left-to-right order plus the raw level of each channel.

- `polarity` **must be set** (`ActiveHigh` or `ActiveLow`); there is no
  default, because the module's output has not been checked yet.
- `s1IsLeftmost` (default `true`) says which end S1 is on.
- A failed read throws `LineSensorError` naming the channel; no partial
  reading is returned.
- 3.3 V compatibility of the module's outputs is a hardware check, not
  something this code can verify.

**`LineFollower`** turns a reading into suggested left/right track speeds.
It drives nothing and is not connected to the motor driver yet.

- Position = average weight of the active sensors (default weights −2, −1, 0,
  +1, +2). Error = position − middle sensor's weight.
- `left = base + gain × error`, `right = base − gain × error`, each clamped to
  `[0, maxSpeed]`. Positive error (line to the right) steers right.

| Pattern (left → right) | Status | Speeds |
|---|---|---|
| one group of 1 … `maxLineWidth` active, e.g. `00100`, `00110`, `01110` | DETECTED | base ± correction |
| nothing active `00000` | LOST | line-lost policy (default: 0, 0) |
| all active `11111` | AMBIGUOUS (`ALL_ACTIVE`) | 0, 0 |
| split groups, e.g. `10001`, `01010` | AMBIGUOUS (`NON_CONTIGUOUS`) | 0, 0 |
| wider than `maxLineWidth`, e.g. `11110` | AMBIGUOUS (`TOO_WIDE`) | 0, 0 |

All-active could be a junction, a cross marker or a dark patch; it is **not**
treated as a line, and nothing here is treated as a plant. Plant detection is
a separate, still-undecided event.

| `LineFollowerConfig` | Default | Meaning |
|---|---|---|
| `weights` | −2, −1, 0, 1, 2 | strictly increasing, left to right |
| `baseSpeed` | 0.25 | (0, maxSpeed] |
| `correctionGain` | 0.10 | ≥ 0, speed change per unit of error |
| `maxSpeed` | 0.40 | (0, 1] |
| `maxLineWidth` | 3 | 1 … 4 |
| `lineLostPolicy` | `Stop` | or `SearchTowardLastSeen` |
| `searchSpeed` | 0.15 | (0, maxSpeed], search policy only |
| `maxSearchCycles` | 20 | ≥ 1, then the search stops |

`SearchTowardLastSeen` pivots on the spot (one track at `searchSpeed`, the
other stopped) toward the side the line was last seen on, for at most
`maxSearchCycles` lost readings, and never when the line was last seen dead
centre or not at all.

These defaults are **safe starting points, not tuned values.** Calibration on
the robot, at low speed: set the polarity, confirm S1's side, then raise
`correctionGain` until the robot follows gentle curves without weaving.

### Ultrasonic sensors and obstacle detection (Phase 4)

`UltrasonicSensor` drives one HC-SR04 through `GPIOManager` and times it with
an injectable `IClock`. Its config can only name the ultrasonic TRIG/ECHO
pins, and both must belong to the same sensor, so it can never drive STBY or
a motor line. `measure()` never throws:

1. If ECHO is already HIGH, it reports **StuckHigh** and does not trigger.
2. TRIG HIGH for `triggerPulse` (10 µs), then LOW.
3. Waits up to `echoStartTimeout` (5 ms) for ECHO to rise, otherwise **NoEcho**.
4. Waits up to `echoTimeout` (30 ms) for ECHO to fall, otherwise **EchoTimeout**.
5. distance = echo time × speed of sound (343 m/s) ÷ 2. Outside 2–400 cm gives
   **TooClose** / **OutOfRange**.

Only **Valid** carries a distance. GPIO errors become **GpioFailure**, and TRIG
is driven LOW again on every exit path.

`ObstacleDetector` measures **left, then right**, never both at once, and waits
`interSensorDelay` (60 ms, from the datasheet) after the end of every
measurement before the next ping, so one sensor does not hear the other's echo.

| Reading | Side state |
|---|---|
| Valid, ≤ `thresholdCm` (25 cm) | Obstacle |
| Valid, > `thresholdCm` | Clear |
| NoEcho, StuckHigh, GpioFailure | Fault |
| TooClose, OutOfRange, EchoTimeout | Unknown |

The area is clear **only if both sides are Clear**. The overall state is the
worst side (Fault > Obstacle > Unknown > Clear). The detector only reports: it
does not command the motors and never treats an obstacle as a plant.

**Timing.** `measure()` blocks for up to about 35 ms and one `scan()` for up
to about 190 ms (two quiet periods plus two measurements), so about 5 scans per
second. At 0.2 m/s the robot moves about 4 cm between scans. Scanning must run
on its own thread later, not in the line-following loop. On Linux a 10 µs sleep
usually lasts longer (tens of µs); the HC-SR04 triggers on the falling edge, so
a longer pulse is harmless. Polling ECHO from user space adds jitter of a few
µs to tens of µs (about 0.1–1 cm); a real backend may use kernel edge
timestamps instead, decided after the Pi diagnostics.

**Open space reads as Unknown.** With nothing in range, many HC-SR04 modules
hold ECHO HIGH for about 38 ms, which is longer than `echoTimeout`, so the
result is EchoTimeout → Unknown, and the path is never reported clear. Before
autonomous driving we must decide whether a long echo counts as "nothing in
range" (clear) or stays unknown. Check what your modules do on the Pi first.

### Obstacle safety lock and events (Phase 5)

`ObstacleSafetyMonitor` turns the stream of scans into one answer:
`isMovementPermitted()`. It is a pure state machine with no GPIO, motors,
threads or clock, and it **never starts or resumes the motors**. The
controller (Phase 6) must check the permission itself.

Each scan is assessed as **Fault** (either side Fault), **Obstacle** (either
side an obstacle, or a valid distance ≤ `thresholdCm`), **Clear** (both sides
Clear, Valid, and strictly > `thresholdCm`), or otherwise **Unknown**. Unknown
covers TooClose, OutOfRange, EchoTimeout, a missing distance, a repeated or
skipped scan number, and `invalidate()` (for a later watchdog).

| State | Meaning |
|---|---|
| `LOCKED` | Startup, or locked by unknown readings only |
| `OBSTACLE_DETECTED` | Locked; an obstacle was seen since the last release |
| `SENSOR_FAULT` | Locked; a sensor fault was seen (outranks an obstacle) |
| `CLEAR` | Released: movement permitted |

Rules:
- The monitor starts `LOCKED`.
- Any scan that isn't Clear resets the clear counter to 0 and, from `CLEAR`,
  locks at once.
- Release needs `requiredClearScans` (3, configurable 3–50) **consecutive**
  Clear scans. That rule applies after startup, after an obstacle, and after a
  sensor fault alike: a fault never clears on one good scan.
- Release resets both causes. Further Clear scans keep `CLEAR`.

Events are emitted only on a change, never repeated while nothing changes:

| Event | When |
|---|---|
| `SAFETY_LOCKED` | `CLEAR` → locked (permission revoked) |
| `OBSTACLE_DETECTED` | first obstacle since the last release |
| `SENSOR_FAULT` | first fault since the last release |
| `OBSTACLE_CLEARED` | on release, if an obstacle had been seen |
| `SENSOR_RECOVERED` | on release, if a fault had been seen |
| `SAFETY_RELEASED` | on every release (does not move the robot) |

Each event carries the scan number, the state after it, the scan's assessment,
the full scan (both sides' measurements) and a readable detail, e.g. "left
obstacle at 12.0 cm (Valid: …); right clear at 100.0 cm …". Plants are not
part of this: `PLANT_DETECTED` and `INSPECTION_REQUESTED` stay separate.

### Robot controller, watchdog and command socket (Phase 6)

`RobotController` ties the pieces together. It builds the obstacle detector
**and** the safety monitor from one setting, `obstacleThresholdCm`, so the two
can never disagree.

| State | Meaning | Leaves by |
|---|---|---|
| `IDLE` | stopped | `START` |
| `LINE_FOLLOWING` | line-follower speeds applied each step | `STOP`, a safety stop, line lost |
| `SAFETY_STOP` | stopped by the safety lock (obstacle, fault, stale scans) | `RESUME` once permitted, `STOP` |
| `LINE_LOST` | stopped: line lost or ambiguous (e.g. all five sensors on) | `RESUME`, `STOP` |
| `EMERGENCY_STOP` | latched, motors off | `RESET` only |
| `ERROR` | any internal failure, motors latched off | `RESET` only |

Priority on every control step, highest first:

1. Emergency stop or error: nothing else runs.
2. **Watchdog:** no obstacle scan for `scanTimeout` (500 ms) calls
   `ObstacleSafetyMonitor::invalidate()`. Permission is revoked and the
   three-clear-scan rule starts again.
3. Safety lock, sensor faults and stale data stop the motors and move
   `LINE_FOLLOWING` to `SAFETY_STOP`. An obstacle scan stops the motors the
   moment it arrives, without waiting for the next step.
4. Controlling client: if the client that started the robot disconnects, or
   sends nothing for `clientTimeout` (2 s), the robot stops and goes to `IDLE`.
5. Only then are the line follower's speeds applied.

The robot **never restarts by itself**. `START` and `RESUME` need permission
right now (three consecutive clear scans, and a last scan under 500 ms old).
After a safety stop clears, the robot stays stopped until `RESUME`.

**Runtime.** The main thread handles the socket and calls `step()` every
20 ms. A separate scan thread runs the blocking (~190 ms) obstacle scans, so
socket commands and steering never wait for a scan. `GPIOManager` now
serializes access with an internal mutex. If the scan thread stalls or dies,
the watchdog stops the robot.

**Protocol.** A Unix socket, one JSON object per line:

```
{"command":"STATUS","id":1}
{"ok":true,"id":1,"command":"STATUS","state":"IDLE","message":"ok","status":{...}}
{"command":"START","mode":"LINE_FOLLOW","id":2}
{"ok":false,"id":2,"command":"START","state":"IDLE",
 "error":{"code":"NOT_PERMITTED","message":"START refused: safety state LOCKED, 0/3 consecutive clear scans"}}
```

Commands: `STATUS`, `DIAGNOSTICS` (last scan per side, line reading, recent
events), `START`, `STOP`, `RESUME`, `EMERGENCY_STOP`, `RESET`. Unknown fields,
wrong types, duplicate keys and unknown commands are rejected. Error codes:
`INVALID_JSON`, `INVALID_REQUEST`, `UNKNOWN_COMMAND`, `MESSAGE_TOO_LARGE`,
`TOO_MANY_CLIENTS`, `NOT_PERMITTED`, `INVALID_STATE`, `EMERGENCY_STOP_ACTIVE`,
`CONTROLLER_ERROR`, `SHUT_DOWN`, `INTERNAL_ERROR`. Only valid requests count
as heartbeats. Exception (Phase 7): `EMERGENCY_STOP` and `STOP` are carried
out whenever `"command"` names them, even with a bad `id` or an extra field;
the response then has a `"warning"`. Text that is not valid JSON is never
acted on.

Socket safety:
- Local only (no TCP). Created with mode 0660; world access is refused.
- It refuses to start if the path is a regular file (it never deletes one)
  or if another controller is already listening.
- Limits: 4 clients, 4096-byte messages. A 5th connection is still accepted
  as *restricted*: its first line may be `EMERGENCY_STOP` or `STOP` (anything
  else gets `TOO_MANY_CLIENTS`), then it is closed. At most 4 restricted
  connections wait at once; the oldest is dropped first. A full server can
  never block an emergency stop.
- If handling a request throws unexpectedly, that client gets
  `INTERNAL_ERROR` and is closed, the controller latches `ERROR` (motors off,
  `RESET` required), and the server keeps running.
- A command sent just before a client disconnects is still carried out (for
  example a one-shot `EMERGENCY_STOP`).

The Python client is `src/controller_client.py` (standard library only):

```python
from controller_client import ControllerClient
with ControllerClient("/tmp/pb.sock") as robot:
    print(robot.status()["state"])
```

### Safety and concurrency validation (Phase 7)

`tests/test_concurrency_safety.cpp` and the `p7` cases in
`tests/test_socket_server.cpp` check:
- **Commands that land mid-scan.** The obstacle scan runs outside the
  controller lock, so the tests inject EMERGENCY_STOP, STOP, START, RESUME, a
  disconnect, a watchdog expiry and a shutdown inside a scan's inter-sensor
  wait. Each test then checks that the scan's late result cannot override the
  command or restart the motors.
- **Exact timeout boundaries.** The sensor watchdog stays fresh at exactly
  500 ms and goes stale at 500 ms + 1 µs. The client heartbeat is still alive at
  exactly 2000 ms and expires at 2000 ms + 1 µs.
- **A seeded random run** of 3000 commands, scans, line changes and time
  jumps, checking the safety rules after every step:
  - STBY never HIGH
  - non-zero PWM only while LINE_FOLLOWING with permission and a fresh scan
  - LINE_FOLLOWING entered only by a successful START or RESUME
  - only a control step turns the motors on
- **Shutdown with clients connected:** both by destroying the server and
  through the full runtime with real threads and a real socket.

The mock executable no longer records every GPIO read or PWM write
(`setEventRecording(false)`, `setHistoryRecording(false)`). Its memory stays
flat at about 2 MB, where before it grew by about 4 MB/s.

### Logging and control-loop stalls (Phase 7.1)

**Logging never blocks safety handling (F6).**
- The controller and the runtime write through `AsyncLineLog`: a bounded
  queue of 256 lines with its own writer thread.
- Adding a line never waits for the output. If the output stops accepting
  data (a terminal paused with Ctrl+S, `screen` copy mode, a full pipe, a
  stalled journald), lines queue and then are dropped and counted. A note is
  written when output resumes. The `DIAGNOSTICS` event list is unaffected.
- At exit the runtime waits at most about 1 s for the log, after the motors
  and GPIO are already safe.

**Control-loop supervisor (F7).**
- A third thread calls `superviseControlLoop()` every 20 ms.
- If the robot is LINE_FOLLOWING and no control step has run for more than
  `controlStallTimeout` (200 ms), it stops the motors, enters SAFETY_STOP and
  records `CONTROL_LOOP_STALL`. RESUME is required to move again.
- It waits at most 50 ms for the controller lock and never touches the
  motors without it. If the lock is busy, it records that and retries.

**What this does not cover.** These are best-effort times, not real-time
guarantees: standard Linux scheduling can delay any thread, especially under
CPU load. The supervisor lives in the same process, so it can't help when:
- the whole process is paused, killed or crashed (GPIO lines generally keep
  their last level, and hardware PWM keeps running)
- the system hangs
- a thread stalls while holding the controller lock

Planned backstops for those cases:
- **systemd `WatchdogSec`** (with the service, Phase 9/10): kills a hung
  controller.
- **The Pi's hardware watchdog:** reboots a hung system.
- **A ~10 kΩ pull-down resistor on STBY (hardware checklist):** keeps the
  driver disabled whenever the GPIO is not actively driving it HIGH.
- **Optional:** real-time scheduling (`SCHED_FIFO`) and `mlockall` on the
  Pi, after measurement.

### Python dashboard integration (Phase 8.2)

The Streamlit dashboard (`src/dashboard.py`) talks to this controller over the
Unix socket. Python keeps the camera, AI model, image checks and SQLite; it
never opens a GPIO line in controller mode.

```
 Streamlit sessions (any number)
        |  read cached snapshot only (no socket I/O)
        v
 RobotLink  (src/robot_link.py, one per process)          one-shot connection
   - one persistent ControllerClient connection   <----   EMERGENCY STOP button
   - heartbeat thread: STATUS every 0.5 s                  (send_emergency_stop,
   - reconnect with backoff 0.5 s -> 5 s                    never waits for the
        |                                                   shared connection)
        v
 /run/payirbot/controller.sock  ->  payirbot_controller (C++, owns all GPIO)
```

**Backend selection** (`src/config.py`, environment variables):

| Variable | Default | Meaning |
|---|---|---|
| `PAYIRBOT_ROBOT_BACKEND` | `controller` | `controller`: talk to this C++ controller. `legacy_esp32`: old Python GPIO pulses to the ESP32 (refused while a controller socket is live). `none`: no robot control; inspection only. Any other value is an error at start-up. |
| `PAYIRBOT_CONTROLLER_SOCKET` | `/run/payirbot/controller.sock` | Socket path. For Mac development point it at a mock controller started with `--socket`. |

**Dashboard behaviour in controller mode**

- **EMERGENCY STOP**: sent on its own short connection with a 1 s timeout, so a
  busy or broken shared connection cannot delay it. The dashboard says
  "CONFIRMED" only when the controller answers with state `EMERGENCY_STOP` (or
  `ERROR`); anything else is shown as **NOT CONFIRMED** with an instruction to
  cut motor power with the physical switch.
- **RESET**: shown only in `EMERGENCY_STOP` or `ERROR`, behind a confirmation
  checkbox. RESET returns to `IDLE`; it never moves the robot.
- **START / RESUME**: one button. It sends `START` from `IDLE` and `RESUME` from
  `SAFETY_STOP` or `LINE_LOST`; the controller still checks the safety lock.
- **Reconnection**: if the connection drops, the controller stops the robot
  (client disconnect). After reconnecting, START/RESUME are refused with code
  `RECONNECTED` until the operator presses *Acknowledge reconnection*. Nothing
  is ever restarted automatically.
- **Status**: state, movement permission, clear-scan count, scan age, motor
  speeds and power lock come from the cached heartbeat snapshot; the page warns
  when that snapshot is older than 2 s. *Live robot status* reruns the page
  every 2 s (default on).
- **SCAN PLANT**: STOP, photograph, inspect, then START/RESUME only if the photo
  was accepted. A failed STOP cancels the scan.
- **Auto-scan is unavailable** in controller mode. The controller has no
  plant-detection event yet, and obstacle detection is deliberately not used
  as one.
- Commands other than EMERGENCY STOP share the one connection, so a click can
  wait up to the 1 s request timeout. Status display never waits on the socket.

The heartbeat (0.5 s) stays well inside the controller's 2 s client timeout.
Streamlit reruns, extra browser sessions and module reloads reuse the same
`RobotLink`: it is found by its thread name, so there is only one heartbeat
thread and one controller connection per dashboard process.

**Legacy tools.** `src/robot_keyboard.py` and `src/test_plant_trigger.py` drive
the old ESP32 pins. They exit with code 2 unless
`PAYIRBOT_ROBOT_BACKEND=legacy_esp32`, and also refuse when a controller socket
is live. `src/robot_gpio.py` is kept unchanged (legacy only).

**Running it on the Mac (mock):**

```bash
pi_controller/build/payirbot_controller --backend mock --socket /tmp/payirbot.sock &
PAYIRBOT_CONTROLLER_SOCKET=/tmp/payirbot.sock streamlit run src/dashboard.py
```

The mock sensors report no echo, so the controller sits in `SENSOR_FAULT` and
START is refused with `NOT_PERMITTED`. That is the expected result.

### Physical migration checklist (ESP32 to Pi controller)

Do these in order, with the battery disconnected, before the C++ controller
is ever started on the robot. Each pin the legacy code used collides with this
controller's pin map (BCM 25 is STBY), so both must never be wired at once.

1. **Stop all legacy software on the Pi.** Stop the dashboard, and make sure
   `robot_keyboard.py` and `test_plant_trigger.py` are not running or started
   by any service or cron job.
2. **Set the backend.** In every environment that starts the dashboard
   (shell profile, systemd unit), set `PAYIRBOT_ROBOT_BACKEND=controller`.
3. **Disconnect the ESP32 from the Pi.** Remove every jumper between the ESP32
   and Pi BCM 6, 17, 22, 23, 24, 25 and 27 (the legacy pulse lines), and the
   shared ground lead to the ESP32 if it is no longer needed. Unpower the ESP32
   or remove it so it cannot drive the TB6612, IR array, ultrasonics or servo.
4. **Check the wiring against the pin table** above (BCM numbers, not physical
   pin numbers), with a meter, before power is applied.
5. **Electrical checks still open:** IR module output level (3.3 V or level
   shifted), HC-SR04 ECHO dividers, common ground, TB6612 current against both
   motors' stall current, battery arrangement, servo supply.
6. **Fit a ~10 kΩ pull-down on STBY** so the driver stays off whenever the Pi
   is not actively driving the line.
7. **Socket permissions** (with the systemd service, later): `/run/payirbot`
   owned by a `payirbot` group, socket mode 0660, dashboard user in that group.
8. **First power-up with the motors lifted off the ground** and the physical
   power switch within reach. The controller starts in `IDLE` with STBY LOW and
   never moves on its own.
9. **Only after a real GPIO backend exists and is reviewed:** set
   `PAYIRBOT_ALLOW_MOTOR_POWER`, which CMake refuses today.

### systemd service and watchdog (Phase 9)

`deploy/` holds the service unit, install scripts and the deployment guide
(`deploy/README.md`). The controller speaks the systemd notification
protocol directly (`SystemdNotify.h`, no libsystemd), and only when systemd
sets `NOTIFY_SOCKET`:

- `READY=1` once the command socket listens (state `IDLE`, STBY LOW).
- `WATCHDOG=1` every half `WatchdogSec`, sent from the main loop and only
  while the loop-supervisor and obstacle-scan threads have each made progress
  within `min(1 s, WatchdogSec/2)`. A stalled main loop sends nothing at all.
  Otherwise the controller logs `withholding watchdog ping: <thread> silent
  for N ms` and systemd restarts it.
- `STOPPING=1` when shutdown begins.
- Sending never blocks or throws. A malformed `NOTIFY_SOCKET` /
  `WATCHDOG_USEC` / `WATCHDOG_PID` refuses start-up with exit 2.

## Build and test on the Mac (mock backend only)

Requirements: a C++17 compiler (Apple Clang works) and CMake ≥ 3.16. No other
dependencies.

```bash
cd pi_controller
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

Warnings are enabled (`-Wall -Wextra -Wpedantic -Wshadow -Wconversion …`) and
treated as errors. To see every unit test: `./build/payirbot_tests`.

Run the controller with the mock backend:

```bash
./build/payirbot_controller --backend mock                  # Ctrl+C to stop
./build/payirbot_controller --backend mock --run-seconds 2  # stops by itself
./build/payirbot_controller --backend mock --socket /tmp/pb.sock   # accept JSON commands
```

Without `--backend mock` it refuses to start. With the mock backend nothing
drives the ECHO lines, so both ultrasonic sensors report faults and `START` is
refused with `NOT_PERMITTED`. That is the intended fail-safe behaviour.

The Python tests (`make test` in the repository root) include an integration
test that runs this executable when it has been built.

### CMake options

| Option | Default | Meaning |
|---|---|---|
| `PAYIRBOT_ALLOW_MOTOR_POWER` | OFF | Setting it ON is refused by CMake (fatal error) until motor power is verified and approved. |
| `PAYIRBOT_WARNINGS_AS_ERRORS` | ON | `-Werror` |
| `PAYIRBOT_BUILD_TESTS` | ON | Build `payirbot_tests` and register CTest tests |

## Not done yet

- Real Raspberry Pi GPIO backend (waits for the Pi diagnostics).
- Real PWM backend for PWMA/PWMB (depends on the Pi diagnostics).
- Real clock / edge-timing backend for the ultrasonic sensors (depends on the
  Pi diagnostics).
- Plant detection (`PLANT_DETECTED`, `INSPECTION_REQUESTED`): the method is
  still undecided.
- Servo control, manual drive mode.
- The systemd service is prepared (`deploy/`) but has not run on a Pi; it
  runs the mock backend until a real one exists.
- An auto-scan trigger in controller mode (needs the plant-detection method).
- No hardware has been tested. Every result so far comes from the mock backend.

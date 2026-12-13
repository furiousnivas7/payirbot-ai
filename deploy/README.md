# Deploying PayirBot on the Raspberry Pi

This folder turns the C++ controller (`pi_controller/`) into a systemd
service, and optionally runs the dashboard as one too.

**Status: prepared and tested on the Mac only.** The scripts have not run on a
Raspberry Pi yet, and the controller still has **only the mock backend**: as
a service it accepts commands and reports status, but drives no real pins.
Motor power stays locked (STBY LOW) in every build.

| File | What it does |
|---|---|
| `build_pi.sh` | Release build + all tests, as your normal user (never root). Motor power is configured OFF. |
| `install_pi.sh` | Installs the binary and unit files. Checks the binary first. Does not enable or start anything unless asked. |
| `uninstall_pi.sh` | Stops, disables and removes what `install_pi.sh` added. |
| `check_pi.sh` | Read-only report: board, OS, kernel, GPIO chips and line owners, libgpiod/lgpio/pigpio, the 17 controller pins (mode/level/pull), PWM, boot config and overlays, audio, hardware watchdog (sysfs only), under-voltage flags, Python, groups, service state, socket, controller STATUS. Claims no GPIO line, writes nothing, opens no watchdog device. |
| `systemd/payirbot-controller.service` | The controller unit. |
| `systemd/payirbot-dashboard.service.in` | Optional dashboard unit template. |

## How the service behaves

```
boot ──> payirbot-controller.service (User=payirbot)
           │  creates /run/payirbot (payirbot:payirbot, 0750)
           │  controller creates controller.sock (0660)  → only the payirbot group can connect
           │  READY=1 once the socket listens            → systemd marks the unit started
           │  state IDLE, motor power locked, STBY LOW   → nothing moves without START
           │  WATCHDOG=1 about every 1 s, only while the main loop,
           │  loop supervisor and obstacle-scan threads all make progress
           ▼
dashboard (in the payirbot group) ──> START / STOP / E-STOP / STATUS over the socket
```

- **Startup is safe.** The controller starts in `IDLE` with STBY LOW. Movement
  needs a START from the dashboard *and* three consecutive clear obstacle
  scans. Enabling the service at boot cannot move the robot.
- **Shutdown** (`systemctl stop`, reboot): SIGTERM → the controller sends
  `STOPPING=1`, stops the motors, drives every output LOW (STBY first) and
  releases the lines. `TimeoutStopSec=10s`.
- **Watchdog** (`WatchdogSec=2s`): if the main loop, supervisor or scan thread
  stalls, pings stop. systemd then kills the controller with SIGABRT and
  restarts it. While it runs, the controller logs `withholding watchdog ping:
  <thread> silent for N ms`.
- **Restart** (`Restart=on-failure`, after 3 s): a restarted controller starts
  in `IDLE` again. The dashboard reconnects but refuses START/RESUME until
  the operator presses *Acknowledge reconnection*. After 5 failed starts in
  2 minutes systemd stops trying.
- **No restart** for errors a restart cannot fix: exit 1 (GPIO initialisation
  failed), 2 (bad arguments or a malformed systemd environment), 4 (setup
  failed, for example the socket path is taken by something else).
- **Hardening**: no network (`PrivateNetwork`), Unix sockets only, no devices
  (`PrivateDevices`), no capabilities, read-only system.

**What the watchdog cannot do.** It restarts a hung *process*. What the GPIO
lines do between the kill and the restart depends on the real GPIO backend
(not written yet). The hardware backstop is a pull-down resistor on STBY, so
the motor driver is off whenever the Pi is not actively driving it. Standard
Linux gives no hard real-time guarantee: every time in this file is best
effort.

## Install

On the Pi, from the repository folder. Read each step's output before the next.

```bash
deploy/check_pi.sh                 # 1. what is this Pi? (keep the output)
deploy/build_pi.sh                 # 2. build + test, as your user
sudo deploy/install_pi.sh --dry-run   # 3. preview every action
sudo deploy/install_pi.sh          # 4. install files (not enabled, not started)
sudo systemctl start payirbot-controller.service   # 5. try it
deploy/check_pi.sh                 # 6. state IDLE, motor power locked: True
sudo systemctl enable payirbot-controller.service  # 7. only when happy: start at boot
```

`build_pi.sh` needs `cmake` and a C++17 compiler. It installs nothing; if a
tool is missing it says so. Package names depend on your OS release (on
current Raspberry Pi OS: `sudo apt install cmake g++`).

**Dashboard access to the socket.** Either run the dashboard as a service:

```bash
sudo deploy/install_pi.sh --with-dashboard "$USER"      # uses ./.venv, listens on 127.0.0.1
```

(the unit adds the `payirbot` group, and `video` if that group exists, for
the camera), or run it by hand as a user in the `payirbot` group:

```bash
sudo usermod -aG payirbot "$USER"   # then log out and back in
streamlit run src/dashboard.py      # PAYIRBOT_ROBOT_BACKEND=controller is the default
```

The dashboard has no login and can send START. Keep it on `127.0.0.1`
unless the network is trusted; `--dashboard-address 0.0.0.0` prints a warning
for that reason. The installer does not create the Python virtualenv: set
it up first (see the main README); the Pi uses `requirements-pi.txt`.

**Updating:** `deploy/build_pi.sh`, then `sudo deploy/install_pi.sh --start`.
A changed unit file is backed up as `*.service.bak-<timestamp>` before being
replaced. Restarting the controller stops the robot (it is a client
disconnect) and comes back in `IDLE`.

**Removing:** `sudo deploy/uninstall_pi.sh` (`--dry-run` first). It keeps the
`payirbot` account unless you pass `--remove-account`, and never touches the
repository, models, datasets, the inspection database or photos.

## Troubleshooting

Start with `deploy/check_pi.sh` and `journalctl -u payirbot-controller -n 50`.

| Symptom | Likely cause and fix |
|---|---|
| Dashboard: "Controller not connected … No such file or directory" | Service not running: `systemctl status payirbot-controller`. |
| Dashboard: "… Permission denied" | Dashboard user not in the `payirbot` group (`id`), or logged in before being added: log out and in, or restart the dashboard service. |
| Service fails at once with status 2 | Bad arguments or systemd environment; the journal shows the `error:` line. Do not edit `ExecStart` to another backend: only `mock` exists. |
| Status 4, "another server is already listening" | A second controller is running (for example one started by hand). Stop it. |
| Status 4, "exists and is not a socket" | Something else is at `/run/payirbot/controller.sock`. The controller never deletes it: inspect and remove it yourself. |
| Restarts with `Result: watchdog` | A thread stalled. The journal shows which (`withholding watchdog ping: …`). Check CPU load (model inference, other processes) and `systemctl show -p NRestarts`. |
| `start-limit-hit` | Five failures in two minutes. Fix the cause, then `sudo systemctl reset-failed payirbot-controller`. |
| START refused `NOT_PERMITTED`, safety `SENSOR_FAULT` | Expected with the mock backend: there are no real sensors, so the safety lock never opens. |
| `systemd-analyze verify` rejects the units during install | Nothing was installed. The message names the line; report it with the `check_pi.sh` output. |

## Moving to real hardware (later, reviewed steps)

The service file is ready for the mock controller only. Real hardware needs,
in this order, each as a separate reviewed change:

1. **Pi diagnostics**: run `deploy/check_pi.sh > pi-diagnostics.txt 2>&1` (no sudo) and send the file. It decides the libgpiod
   version, the GPIO chip, PWM availability and permissions.
2. **Real GPIO / PWM / timing backends** written against those headers, and
   tested on the bench with the motors disconnected.
3. **This unit**: `--backend <real>`, `PrivateDevices=no` with
   `DeviceAllow=` lines for exactly the GPIO (and PWM) devices found in
   step 1, and the matching group in `SupplementaryGroups=`. Nothing is
   assumed until step 1.
4. **The physical migration checklist** in `pi_controller/README.md` (ESP32
   disconnected, wiring checked, STBY pull-down, electrical checks).
5. **Motor power** (`PAYIRBOT_ALLOW_MOTOR_POWER`), which CMake refuses today.

Also on the Pi: run the C++ tests under ThreadSanitizer and AddressSanitizer
(they cannot run on this Mac), and measure emergency-stop latency and
watchdog ping gaps under real load.

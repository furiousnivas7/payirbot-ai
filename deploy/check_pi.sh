#!/usr/bin/env bash
# Read-only PayirBot deployment and Raspberry Pi diagnostics. Changes nothing,
# needs no root, never sends a movement command (STATUS only).
#
#   deploy/check_pi.sh            full report (paste it when asking for help)
#
# Safe on any machine: sections that do not apply print "not present".
set -u

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SOCKET="${PAYIRBOT_CONTROLLER_SOCKET:-/run/payirbot/controller.sock}"
section() { printf '\n===== %s =====\n' "$1"; }
have() { command -v "$1" >/dev/null 2>&1; }

section "BOARD"
if [ -r /proc/device-tree/model ]; then tr -d '\0' < /proc/device-tree/model; echo; else echo "not present (not a Raspberry Pi?)"; fi
section "OS"
if [ -r /etc/os-release ]; then cat /etc/os-release; else uname -a; fi
section "KERNEL / ARCH"
uname -srm
section "TOOLS"
for tool in cmake c++ g++ python3 systemctl systemd-analyze pkg-config gpiodetect gpioinfo; do
    if have "$tool"; then printf '%-16s %s\n' "$tool" "$("$tool" --version 2>&1 | head -1)"; else printf '%-16s not found\n' "$tool"; fi
done
section "GPIO CHIPS"
ls -l /dev/gpiochip* 2>&1 || true
if have gpiodetect; then gpiodetect 2>&1 || true; fi
section "LIBGPIOD (headers)"
if have pkg-config; then pkg-config --modversion libgpiod 2>&1 || true; fi
ls /usr/include/gpiod.h* 2>&1 || true
section "PWM"
ls /sys/class/pwm 2>&1 || true
section "BOOT CONFIG (gpio/pwm lines)"
for f in /boot/firmware/config.txt /boot/config.txt; do
    if [ -r "$f" ]; then echo "$f:"; grep -nE 'dtoverlay|dtparam|gpio|pwm' "$f" || echo "  (no matching lines)"; fi
done
section "USER AND GROUPS"
echo "user: $(id -un)  groups: $(id -Gn)"
if id payirbot >/dev/null 2>&1; then echo "service account: $(id payirbot)"; else echo "service account payirbot: not present"; fi
section "SERVICES"
if have systemctl; then
    for unit in payirbot-controller.service payirbot-dashboard.service; do
        printf '%-30s enabled=%s active=%s\n' "$unit" "$(systemctl is-enabled "$unit" 2>/dev/null || true)" \
            "$(systemctl is-active "$unit" 2>/dev/null || true)"
    done
    systemctl show payirbot-controller.service -p MainPID -p ExecMainStatus -p NRestarts -p WatchdogUSec \
        -p Result 2>/dev/null || true
    if have journalctl; then
        echo "-- last controller log lines (may need the adm/systemd-journal group):"
        journalctl -u payirbot-controller.service -n 15 --no-pager 2>&1 | tail -15 || true
    fi
else
    echo "systemctl not present"
fi
section "CONTROLLER SOCKET"
ls -ld "$(dirname "$SOCKET")" 2>&1 || true
ls -l "$SOCKET" 2>&1 || true
PY="$REPO_DIR/.venv/bin/python"
[ -x "$PY" ] || PY="$(command -v python3 || true)"
if [ -S "$SOCKET" ] && [ -n "$PY" ]; then
    PAYIRBOT_CHECK_SOCKET="$SOCKET" "$PY" - "$REPO_DIR/src" <<'PYEOF' 2>&1 || true
import json, os, sys
sys.path.insert(0, sys.argv[1])
from controller_client import ControllerClient
client = ControllerClient(os.environ["PAYIRBOT_CHECK_SOCKET"], timeout=2.0)
try:
    status = client.status()
    motors = status.get("motors", {})
    print("controller state:", status.get("state"), "-", status.get("stateReason"))
    print("motor power locked:", motors.get("powerLocked"), " speeds L/R:", motors.get("leftSpeed"), motors.get("rightSpeed"))
    print("safety:", json.dumps(status.get("safety", {})))
finally:
    client.close()
PYEOF
else
    echo "no controller socket at $SOCKET (service not running, or no access: is this user in the payirbot group?)"
fi

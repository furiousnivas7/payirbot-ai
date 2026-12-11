#!/usr/bin/env bash
# Install the PayirBot controller as a systemd service on Raspberry Pi OS.
#
#   deploy/build_pi.sh                       (first, as your normal user)
#   sudo deploy/install_pi.sh --dry-run      preview every action
#   sudo deploy/install_pi.sh                install files only
#   sudo deploy/install_pi.sh --enable --start
#
# Options:
#   --dry-run               print the actions; change nothing (no root needed)
#   --root DIR              install the files under DIR instead of / and skip
#                           accounts and systemctl (staging and tests)
#   --binary PATH           controller binary (default pi_controller/build-pi/payirbot_controller)
#   --enable                start the controller at boot (default: not enabled)
#   --start                 (re)start the controller now (default: not started)
#   --with-dashboard USER   also install the dashboard unit, running as USER
#   --venv DIR              Python virtualenv for the dashboard (default REPO/.venv)
#   --dashboard-address A   dashboard listen address (default 127.0.0.1)
#
# Safety: the controller always starts IDLE with STBY LOW and never moves on
# its own, so --enable/--start cannot move the robot. The binary is checked
# before installation: it must be the mock-only PayirBot controller and its
# own smoke run must end with all outputs LOW and STBY LOW.
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
UNIT_SRC="$REPO_DIR/deploy/systemd/payirbot-controller.service"
DASH_SRC="$REPO_DIR/deploy/systemd/payirbot-dashboard.service.in"
BINARY="$REPO_DIR/pi_controller/build-pi/payirbot_controller"
ROOT=""
DRY_RUN=0
ENABLE=0
START=0
DASH_USER=""
VENV_DIR="$REPO_DIR/.venv"
DASH_ADDR="127.0.0.1"

die() { echo "install_pi.sh: $*" >&2; exit "${2:-1}"; }

while [ $# -gt 0 ]; do
    case "$1" in
        --dry-run) DRY_RUN=1 ;;
        --root) [ $# -ge 2 ] || die "--root needs a directory" 2; ROOT="$2"; shift ;;
        --binary) [ $# -ge 2 ] || die "--binary needs a path" 2; BINARY="$2"; shift ;;
        --enable) ENABLE=1 ;;
        --start) START=1 ;;
        --with-dashboard) [ $# -ge 2 ] || die "--with-dashboard needs a user" 2; DASH_USER="$2"; shift ;;
        --venv) [ $# -ge 2 ] || die "--venv needs a directory" 2; VENV_DIR="$2"; shift ;;
        --dashboard-address) [ $# -ge 2 ] || die "--dashboard-address needs a value" 2; DASH_ADDR="$2"; shift ;;
        -h|--help) sed -n '2,26p' "$0"; exit 0 ;;
        *) die "unknown option: $1 (see --help)" 2 ;;
    esac
    shift
done

if [ -n "$ROOT" ]; then
    [ -d "$ROOT" ] || die "--root $ROOT is not a directory" 2
    ROOT="$(cd "$ROOT" && pwd)"
    [ "$ROOT" != "/" ] || die "--root / is the real system; leave --root out instead" 2
fi
if [ -z "$ROOT" ] && [ "$DRY_RUN" -eq 0 ] && [ "$(id -u)" -ne 0 ]; then
    die "needs root to install system files: use sudo (or --dry-run to preview)" 2
fi

run() {
    echo "+ $*"
    if [ "$DRY_RUN" -eq 0 ]; then "$@"; fi
}
# Accounts and systemctl touch the running system: skipped under --root.
system() {
    if [ -n "$ROOT" ]; then echo "  skipped (--root): $*"; else run "$@"; fi
}
install_file() {  # install_file SRC DEST MODE  (backs up a different existing file)
    local src="$1" dest="$2" mode="$3"
    run mkdir -p "$(dirname "$dest")"
    if [ -e "$dest" ] && ! cmp -s "$src" "$dest"; then
        run cp -p "$dest" "$dest.bak-$(date +%Y%m%d%H%M%S)"
    fi
    run install -m "$mode" "$src" "$dest"
}

echo "== PayirBot controller install $([ "$DRY_RUN" -eq 1 ] && echo '(DRY RUN: nothing is changed)')"
if [ -r /etc/os-release ]; then
    echo "   OS: $(. /etc/os-release && echo "${PRETTY_NAME:-unknown}")"
fi
echo "   Machine: $(uname -sm)   Target: ${ROOT:-/}"

# ── Checks (read-only) ────────────────────────────────────────────────────
[ -f "$UNIT_SRC" ] || die "missing $UNIT_SRC"
grep -q -- '--backend mock' "$UNIT_SRC" || die "$UNIT_SRC does not name --backend mock; refusing"
[ -x "$BINARY" ] || die "controller binary not found: $BINARY (build it first: deploy/build_pi.sh)"

help_text="$("$BINARY" --help 2>&1 || true)"
case "$help_text" in
    *"Only the mock backend is available"*) ;;
    *) die "$BINARY is not the mock-only PayirBot controller; refusing to install it" ;;
esac
smoke="$(env -u NOTIFY_SOCKET -u WATCHDOG_USEC -u WATCHDOG_PID "$BINARY" --backend mock --run-seconds 0 2>&1 || true)"
case "$smoke" in
    *"Shutdown complete: all outputs LOW, STBY LOW"*) echo "   Binary check: mock-only controller, smoke run ended with STBY LOW" ;;
    *) printf '%s\n' "$smoke" >&2; die "smoke run of $BINARY did not end safely; refusing to install it" ;;
esac

CAMERA_GROUP=""
if [ -n "$DASH_USER" ]; then
    [ -f "$DASH_SRC" ] || die "missing $DASH_SRC"
    [ -x "$VENV_DIR/bin/streamlit" ] || die "no streamlit in $VENV_DIR (set up the dashboard's virtualenv first, or pass --venv)"
    if [ -z "$ROOT" ]; then
        id "$DASH_USER" >/dev/null 2>&1 || die "user '$DASH_USER' does not exist"
        if command -v getent >/dev/null 2>&1 && getent group video >/dev/null 2>&1; then CAMERA_GROUP="video"; fi
    fi
    case "$DASH_ADDR" in
        127.0.0.1|localhost|::1) ;;
        *) echo "   WARNING: dashboard on $DASH_ADDR: anyone who can reach it can send START to the robot (no login)." ;;
    esac
fi
if [ -z "$ROOT" ]; then
    command -v systemctl >/dev/null 2>&1 || die "systemctl not found: this script needs a systemd system"
fi

# ── Accounts ─────────────────────────────────────────────────────────────
echo "== Service account payirbot"
if [ -n "$ROOT" ]; then
    system groupadd --system payirbot
    system useradd --system --gid payirbot --no-create-home --home-dir /nonexistent --shell /usr/sbin/nologin payirbot
else
    if getent group payirbot >/dev/null 2>&1; then echo "   group payirbot exists"; else run groupadd --system payirbot; fi
    if id payirbot >/dev/null 2>&1; then echo "   user payirbot exists"; else
        run useradd --system --gid payirbot --no-create-home --home-dir /nonexistent --shell /usr/sbin/nologin payirbot
    fi
fi

# ── Files ────────────────────────────────────────────────────────────────
echo "== Files"
install_file "$BINARY" "$ROOT/usr/local/lib/payirbot/payirbot_controller" 0755

TMP_DIR="$(mktemp -d)"
trap 'rm -rf "$TMP_DIR"' EXIT
cp "$UNIT_SRC" "$TMP_DIR/payirbot-controller.service"
if [ -n "$DASH_USER" ]; then
    sed -e "s|@DASHBOARD_USER@|$DASH_USER|g" -e "s|@REPO_DIR@|$REPO_DIR|g" -e "s|@VENV_DIR@|$VENV_DIR|g" \
        -e "s|@DASHBOARD_ADDRESS@|$DASH_ADDR|g" -e "s|@CAMERA_GROUP@|$CAMERA_GROUP|g" \
        "$DASH_SRC" > "$TMP_DIR/payirbot-dashboard.service"
    if grep -q '@[A-Z_]*@' "$TMP_DIR/payirbot-dashboard.service"; then die "unfilled placeholder in the dashboard unit"; fi
fi
if [ -z "$ROOT" ] && [ "$DRY_RUN" -eq 0 ] && command -v systemd-analyze >/dev/null 2>&1; then
    echo "+ systemd-analyze verify (before installing the units)"
    systemd-analyze verify "$TMP_DIR"/*.service || die "systemd-analyze rejected the unit files; units not installed"
fi
install_file "$TMP_DIR/payirbot-controller.service" "$ROOT/etc/systemd/system/payirbot-controller.service" 0644
if [ -n "$DASH_USER" ]; then
    install_file "$TMP_DIR/payirbot-dashboard.service" "$ROOT/etc/systemd/system/payirbot-dashboard.service" 0644
fi

# ── systemd ──────────────────────────────────────────────────────────────
echo "== systemd"
system systemctl daemon-reload
UNITS="payirbot-controller.service"
if [ -n "$DASH_USER" ]; then UNITS="$UNITS payirbot-dashboard.service"; fi
if [ "$ENABLE" -eq 1 ]; then
    # shellcheck disable=SC2086
    system systemctl enable $UNITS
else
    echo "   Not enabled at boot (pass --enable, or: sudo systemctl enable $UNITS)"
fi
if [ "$START" -eq 1 ]; then
    # restart: a running controller stops the robot (client disconnect) and comes back IDLE.
    # shellcheck disable=SC2086
    system systemctl restart $UNITS
else
    echo "   Not started (pass --start, or: sudo systemctl start payirbot-controller.service)"
fi

echo "== Done. Check with: deploy/check_pi.sh"

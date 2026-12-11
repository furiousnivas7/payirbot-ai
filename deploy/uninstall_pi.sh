#!/usr/bin/env bash
# Remove the PayirBot systemd services installed by deploy/install_pi.sh.
#
#   sudo deploy/uninstall_pi.sh --dry-run    preview
#   sudo deploy/uninstall_pi.sh              stop, disable, remove units + binary
#   sudo deploy/uninstall_pi.sh --remove-account   also delete the payirbot user/group
#
# Options: --dry-run, --root DIR (as for install_pi.sh), --remove-account.
# Stopping the controller stops the robot. Never touches the repository,
# models, datasets, the inspection database or captured photos. Unit backups
# (*.bak-*) made by the installer are kept.
set -euo pipefail

ROOT=""
DRY_RUN=0
REMOVE_ACCOUNT=0
die() { echo "uninstall_pi.sh: $*" >&2; exit "${2:-1}"; }

while [ $# -gt 0 ]; do
    case "$1" in
        --dry-run) DRY_RUN=1 ;;
        --root) [ $# -ge 2 ] || die "--root needs a directory" 2; ROOT="$2"; shift ;;
        --remove-account) REMOVE_ACCOUNT=1 ;;
        -h|--help) sed -n '2,12p' "$0"; exit 0 ;;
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
    die "needs root: use sudo (or --dry-run to preview)" 2
fi

run() {
    echo "+ $*"
    if [ "$DRY_RUN" -eq 0 ]; then "$@"; fi
}
system() {
    if [ -n "$ROOT" ]; then echo "  skipped (--root): $*"; else run "$@"; fi
}

UNIT_DIR="$ROOT/etc/systemd/system"
for unit in payirbot-dashboard.service payirbot-controller.service; do
    if [ -e "$UNIT_DIR/$unit" ]; then
        system systemctl disable --now "$unit"
        run rm -f "$UNIT_DIR/$unit"
    else
        echo "   $unit not installed"
    fi
done
if [ -e "$ROOT/usr/local/lib/payirbot/payirbot_controller" ]; then
    run rm -f "$ROOT/usr/local/lib/payirbot/payirbot_controller"
fi
if [ -d "$ROOT/usr/local/lib/payirbot" ]; then
    run rmdir "$ROOT/usr/local/lib/payirbot" || true
fi
system systemctl daemon-reload
if [ "$REMOVE_ACCOUNT" -eq 1 ]; then
    system userdel payirbot
    system groupdel payirbot
else
    echo "   Kept the payirbot user and group (pass --remove-account to delete them)"
fi
echo "== Done."

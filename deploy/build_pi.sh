#!/usr/bin/env bash
# Build and test the PayirBot controller for deployment (run as your normal
# user, NOT root). Output: pi_controller/build-pi/payirbot_controller.
#
#   deploy/build_pi.sh            Release build + all tests
#   deploy/build_pi.sh --no-tests build only
#
# Motor power stays locked: the build is configured with
# PAYIRBOT_ALLOW_MOTOR_POWER=OFF explicitly (CMake refuses ON anyway).
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SRC_DIR="$REPO_DIR/pi_controller"
BUILD_DIR="$SRC_DIR/build-pi"
RUN_TESTS=1

for arg in "$@"; do
    case "$arg" in
        --no-tests) RUN_TESTS=0 ;;
        -h|--help) sed -n '2,10p' "$0"; exit 0 ;;
        *) echo "build_pi.sh: unknown option: $arg" >&2; exit 2 ;;
    esac
done

if [ "$(id -u)" -eq 0 ]; then
    echo "build_pi.sh: do not build as root; run it as your normal user." >&2
    exit 2
fi
for tool in cmake c++; do
    if ! command -v "$tool" >/dev/null 2>&1; then
        echo "build_pi.sh: '$tool' not found. On Raspberry Pi OS: sudo apt install cmake g++ (check the" >&2
        echo "             package names for your OS release; nothing is installed automatically)." >&2
        exit 1
    fi
done

echo "== Configuring ($BUILD_DIR)"
cmake -S "$SRC_DIR" -B "$BUILD_DIR" -DCMAKE_BUILD_TYPE=Release -DPAYIRBOT_ALLOW_MOTOR_POWER=OFF
echo "== Building"
cmake --build "$BUILD_DIR" -j "$( (command -v nproc >/dev/null && nproc) || echo 2)"
if [ "$RUN_TESTS" -eq 1 ]; then
    echo "== Testing (mock hardware only)"
    (cd "$BUILD_DIR" && ctest --output-on-failure)
fi
echo "== Done: $BUILD_DIR/payirbot_controller"
echo "   Next: sudo deploy/install_pi.sh   (add --dry-run to preview)"

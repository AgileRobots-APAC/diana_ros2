#!/bin/bash
set -euo pipefail

if [[ $# -ne 2 ]]; then
    echo "Usage: $0 <diana3|diana7|diana7g2> <robot_ip>" >&2
    exit 1
fi
ROBOT_TYPE=$1
ROBOT_IP=$2
case "$ROBOT_TYPE" in
    diana3|diana7|diana7g2) ;;
    *) echo "Unsupported robot_type: $ROBOT_TYPE" >&2; exit 1 ;;
esac
if [[ -z "$ROBOT_IP" || "$ROBOT_IP" == -* ]]; then
    echo "A robot IP or hostname is required." >&2
    exit 1
fi

BRINGUP_SOURCE_DIR=src/diana_bringup
BRINGUP_BUILD_DIR=build/diana_bringup
if [[ ! -f "$BRINGUP_BUILD_DIR/CMakeCache.txt" ||
      ! -f "$BRINGUP_SOURCE_DIR/CMakeLists.txt" ]]; then
    echo "Run from the built workspace root." >&2
    exit 1
fi

if ! ping -c 3 -W 1 -- "$ROBOT_IP" >/dev/null; then
    echo "Robot at $ROBOT_IP is not reachable." >&2
    exit 1
fi

# Do not unlock joints, activate FCI or handle control tokens here.
# The operator prepares the robot and supervises the motion tests.
# Reset the opt-in CMake switch even when a test or configuration fails.
restore_test_configuration() {
    local status=$?
    trap - EXIT
    if ! cmake -S "$BRINGUP_SOURCE_DIR" -B "$BRINGUP_BUILD_DIR" \
        -DENABLE_REAL_HARDWARE_TESTS=OFF; then
        echo "Could not disable hardware tests; reconfigure with ENABLE_REAL_HARDWARE_TESTS=OFF." >&2
        exit 1
    fi
    exit "$status"
}
trap restore_test_configuration EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

cmake -S "$BRINGUP_SOURCE_DIR" -B "$BRINGUP_BUILD_DIR" \
    -DBUILD_TESTING=ON -DENABLE_REAL_HARDWARE_TESTS=ON \
    -DROBOT_TYPE="$ROBOT_TYPE" -DROBOT_IP="$ROBOT_IP"

# CTest reports only the selected tests, rather than unrelated historical XML failures.
ctest --test-dir "$BRINGUP_BUILD_DIR" -j1 --no-tests=error --output-on-failure \
    -R '^(test_)?test_hardware_(example_controllers|generic_controller)(\.py)?$'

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

RATE_LIMITING_HEADER=install/libfranka/include/franka/rate_limiting.h
BRINGUP_SOURCE_DIR=src/diana_bringup
BRINGUP_BUILD_DIR=build/diana_bringup
if [[ ! -f "$RATE_LIMITING_HEADER" || ! -f "$BRINGUP_BUILD_DIR/CMakeCache.txt" ||
      ! -f "$BRINGUP_SOURCE_DIR/CMakeLists.txt" ]]; then
    echo "Run from the built workspace root (isolated install layout)." >&2
    exit 1
fi

# Same arm-selection signature as the Humble script and select_diana_arm.sh.
JERK=$(sed -n 's/^constexpr double kMaxTranslationalJerk = \([0-9.]*\).*/\1/p' "$RATE_LIMITING_HEADER")
case "$JERK" in
    2500|2500.0) BUILT_ROBOT_TYPE=diana3 ;;
    3000|3000.0) BUILT_ROBOT_TYPE=diana7 ;;
    5000|5000.0) BUILT_ROBOT_TYPE=diana7g2 ;;
    *) BUILT_ROBOT_TYPE=unknown ;;
esac
if [[ "$BUILT_ROBOT_TYPE" != "$ROBOT_TYPE" ]]; then
    echo "libfranka header is for $BUILT_ROBOT_TYPE, not $ROBOT_TYPE." >&2
    echo "Run src/scripts/select_diana_arm.sh $ROBOT_TYPE and rebuild libfranka and dependents." >&2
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

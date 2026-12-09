#!/bin/bash
# Runs the diana_bringup hardware tests on every Diana arm that is reachable.
#
# Each arm is addressed by the host name <robot_type>.<domain>, e.g. diana3.agile.test, so the
# IP addresses of the arms only have to be configured in /etc/hosts of the test PC:
#
#   192.168.1.10  diana3.agile.test
#   192.168.1.11  diana7.agile.test
#   192.168.1.12  diana7g2.agile.test
#
# Arms whose host name cannot be resolved or that do not answer a ping are skipped.
# libdiana selects the rate limits of the arm at runtime from robot_type and checks it against
# the connected robot, so one build of the workspace is used for all arms.
#
# The JUnit results of every tested arm are copied to reports/<robot_type>/.
#
# Run from the workspace root after colcon build:
#   src/diana_ros2/scripts/run_hardware_tests.sh [domain]

ROBOT_TYPES=(diana3 diana7 diana7g2)

if [ $# -gt 1 ] || [ "$1" = "-h" ] || [ "$1" = "--help" ]; then
    echo "Usage: $0 [domain]"
    echo "  Tests every reachable arm at <robot_type>.<domain> for robot_type in: ${ROBOT_TYPES[*]}"
    echo "  domain defaults to \$DIANA_TEST_DOMAIN, or agile.test if that is not set."
    exit 1
fi

DOMAIN=${1:-${DIANA_TEST_DOMAIN:-agile.test}}
BRINGUP_BUILD_DIR=build/diana_bringup
REPORTS_DIR=reports

if [ ! -d install/libdiana ] || [ ! -d "$BRINGUP_BUILD_DIR" ]; then
    echo "Error: Workspace is not built. Run this script from the workspace root after colcon build."
    exit 1
fi

PASSED=()
FAILED=()
SKIPPED=()

for ROBOT_TYPE in "${ROBOT_TYPES[@]}"; do
    ROBOT_HOST="${ROBOT_TYPE}.${DOMAIN}"
    echo
    echo "=== ${ROBOT_TYPE} (${ROBOT_HOST}) ==="

    echo "[1/3] Checking connectivity to ${ROBOT_HOST}..."
    if ! getent hosts "$ROBOT_HOST" > /dev/null; then
        echo "      -> Cannot resolve ${ROBOT_HOST} (add it to /etc/hosts), skipping."
        SKIPPED+=("$ROBOT_TYPE")
        continue
    fi
    if ! ping -c 3 -W 1 "$ROBOT_HOST" > /dev/null; then
        echo "      -> ${ROBOT_HOST} is not reachable, skipping."
        SKIPPED+=("$ROBOT_TYPE")
        continue
    fi
    echo "      -> Robot reachable."

    echo "[2/3] Configuring diana_bringup hardware tests for ${ROBOT_TYPE} at ${ROBOT_HOST}..."
    if ! cmake "$BRINGUP_BUILD_DIR" -DROBOT_TYPE="$ROBOT_TYPE" -DROBOT_IP="$ROBOT_HOST" > /dev/null; then
        echo "      -> Failed to configure diana_bringup."
        FAILED+=("$ROBOT_TYPE")
        continue
    fi

    echo "[3/3] Running diana_ros2 hardware tests on ${ROBOT_TYPE}..."
    colcon test \
        --base-paths src \
        --packages-select diana_bringup \
        --event-handlers console_direct+ \
        --ctest-args --tests-regex test_hardware
    if colcon test-result --verbose --test-result-base "$BRINGUP_BUILD_DIR"; then
        PASSED+=("$ROBOT_TYPE")
    else
        FAILED+=("$ROBOT_TYPE")
    fi

    # The next arm overwrites the results in the build directory: keep a copy per arm.
    rm -rf "${REPORTS_DIR:?}/${ROBOT_TYPE}"
    mkdir -p "${REPORTS_DIR}/${ROBOT_TYPE}"
    find "$BRINGUP_BUILD_DIR/test_results" -name '*test_hardware*.xml' \
        -exec cp {} "${REPORTS_DIR}/${ROBOT_TYPE}/" \; 2> /dev/null
done

echo
echo "=== Summary ==="
echo "Passed:  ${PASSED[*]:-none}"
echo "Failed:  ${FAILED[*]:-none}"
echo "Skipped: ${SKIPPED[*]:-none}"

if [ ${#FAILED[@]} -ne 0 ]; then
    exit 1
fi
if [ ${#PASSED[@]} -eq 0 ]; then
    echo "Error: No arm was reachable, nothing was tested."
    exit 1
fi

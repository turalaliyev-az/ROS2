#!/bin/bash
# Release gate: everything that can be checked without the robot, in one go.
# Run before installing a new version on a robot; all must pass.
#   tools/check_all.sh          tests + lint of every package, firmware host tests,
#                               robot Python environment against its lock
#   tools/check_all.sh --sim    also the scenario simulation (~11 min)
WS="$(cd "$(dirname "$0")/.." && pwd)"
# The motor firmware the robot runs (since 2026-12-16; the old BTS7960 one is ROS2_DRIVER).
FW="$HOME/Documents/PlatformIO/Projects/HOVER_DRIVE"
export PYTHONUSERBASE="$HOME/.rover/python"   # test what the robot runs
set +u
source /opt/ros/jazzy/setup.bash
cd "$WS" || exit 1
declare -A RESULT
FAILED=0

step() {   # step <name> <command...>
  local name=$1; shift
  echo "=== $name"
  if "$@"; then RESULT[$name]=PASS; else RESULT[$name]=FAIL; FAILED=1; fi
}

PACKAGES="motor_bridge rover_traverse rover_localization rover_bringup rover_perception rover_web rover_wifi rover_files rover_orders rover_tracks rover_depth warehouse_interfaces warehouse_sim warehouse_manager rover_warehouse"
step build colcon build --packages-select $PACKAGES --event-handlers console_cohesion- >/dev/null
source install/setup.bash
step ros-tests bash -c "colcon test --packages-select $PACKAGES \
  --event-handlers console_cohesion- >/dev/null; colcon test-result --verbose"
step python-env tools/python_env/robot_pip.sh check
if [ -x "$FW/test_host/run.sh" ]; then
  step firmware-tests "$FW/test_host/run.sh"
else
  echo "firmware tests not found at $FW"; RESULT[firmware-tests]=MISSING; FAILED=1
fi
if [ "$1" = "--sim" ]; then
  RUN="check_$(date +%Y%m%d_%H%M)"
  step simulation bash -c "cd tools/simulation && python3 setup_homes.py && cd demo && source env.sh \
    && python3 -P harness.py $RUN; rc=\$?; ./down.sh >/dev/null; exit \$rc"
fi

echo
echo "=== summary ($(git -C "$WS" describe --always --dirty --tags))"
for k in "${!RESULT[@]}"; do printf '  %-16s %s\n' "$k" "${RESULT[$k]}"; done
exit $FAILED

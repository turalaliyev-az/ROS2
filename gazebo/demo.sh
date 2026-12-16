#!/bin/bash
# The rover with the hoverboard drive in Gazebo and RViz:
#   ./demo.sh [arena] [build] [gui:=false] [rviz:=false] [repeat:=false]
# Without "arena": the drive's fault tests on a lane. With it: the whole robot (lidar, depth camera, SLAM, Nav2)
# crosses a place full of obstacles.
# The real firmwares (board/, esp32/) turn the wheels of a simulated robot. Nothing here touches the real
# robot: an own ROS domain on this PC only, an own Gazebo partition, a pseudo terminal as the serial port.
# Closing the Gazebo or the RViz window ends it; a second start replaces the first.
HERE="$(cd "$(dirname "$0")" && pwd)"
WS="${HOVER_WS:-$HERE/ws}"
export PYTHONUSERBASE="$HOME/.rover/python"
WHAT=demo
if [ "$1" = arena ]; then WHAT=arena; shift; fi
export ROS_DOMAIN_ID=72 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=hover_$WHAT
[ $WHAT = arena ] && export ROS_DOMAIN_ID=73
unset ROS_LOCALHOST_ONLY
export HOVER_FW_PROCESS="$HERE/build/fw_process"
export HOVER_PTY="${XDG_RUNTIME_DIR:-/tmp}/hover_esp32_$WHAT"
source /opt/ros/jazzy/setup.bash || exit 1
if [ "$1" = build ] || [ ! -f "$WS/install/setup.bash" ]; then
  [ "$1" = build ] && shift
  "$HERE/build_fw.sh" || exit 1
  # built apart: the robot's own ~/ROS2/install stays as it is
  mkdir -p "$WS" && cd "$WS" || exit 1
  colcon build --base-paths "$HERE" "$HOME/ROS2/src/motor_bridge" "$HOME/ROS2/src/rover_bringup" "$HOME/ROS2/src/rover_depth" \
    --packages-select hover_gazebo motor_bridge rover_bringup rover_depth --event-handlers console_direct- \
    --cmake-args -DCMAKE_BUILD_TYPE=Release || exit 1
fi
source "$WS/install/setup.bash" || exit 1
export GZ_SIM_SYSTEM_PLUGIN_PATH="$WS/install/hover_gazebo/lib"
export GZ_SIM_RESOURCE_PATH="$WS/install/hover_gazebo/share/hover_gazebo/models"
if [ $WHAT = arena ]; then
  # Nav2's parameters, the URDF's and the footprint as rover_bringup derives them, from the arena's own profile
  export ROVER_HOME="$HERE/rover_home"
  eval "$(python3 -c '
import os, shlex
from ament_index_python.packages import get_package_share_directory as share
from rover_bringup import profile as p
r = p.load()
p.nav2_params(r, os.path.join(share("rover_bringup"), "config", "nav2_params.yaml"),
              p.generated_dir() / "nav2_params_mapping.yaml", mapping=True)
print("export HOVER_XACRO_ARGS=" + shlex.quote(" ".join(p.xacro_args(r))))
print("export HOVER_FOOTPRINT=" + shlex.quote(p.footprint_text(p.derive(r))))')" || exit 1
fi
if [ -e /usr/share/glvnd/egl_vendor.d/10_nvidia.json ] && nvidia-smi -L >/dev/null 2>&1; then
  export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
  export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
fi

# Gazebo's server can outlive the launch, and two of them in one partition crash the window. Only this
# demo's own processes are looked at: Gazebo and fw_process with the given line in their environment
# (the partition's name: any demo; HOVER_DEMO_RUN: the one this script started).
export HOVER_DEMO_RUN=$$
ours() {
  local p
  for p in /proc/[0-9]*; do
    case "$(readlink "$p/exe" 2>/dev/null)" in
      */ruby*|*/fw_process) grep -qzx "$1" "$p/environ" 2>/dev/null && echo "${p#/proc/}";;
    esac
  done
}
end_ours() {
  local pids i
  pids="$(ours "$1")"
  [ -z "$pids" ] && return
  kill $pids 2>/dev/null
  for i in $(seq 30); do sleep 0.1; pids="$(ours "$1")"; [ -z "$pids" ] && return; done
  kill -9 $pids 2>/dev/null
}
ANY="GZ_PARTITION=$GZ_PARTITION"
if [ -n "$(ours "$ANY")" ]; then echo "An earlier demo still runs: ending it first"; end_ours "$ANY"; sleep 4; fi
trap 'end_ours "HOVER_DEMO_RUN=$$"' EXIT
trap 'kill -INT "$LAUNCH" 2>/dev/null' INT TERM
ros2 launch hover_gazebo $WHAT.launch.xml "$@" &
LAUNCH=$!
# a signal to this script interrupts the wait: wait again until the launch is really over
while kill -0 "$LAUNCH" 2>/dev/null; do wait "$LAUNCH"; done

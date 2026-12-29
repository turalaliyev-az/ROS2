#!/bin/bash
# Make a freshly installed Ubuntu 24.04 laptop the robot's computer.
#
# On the new laptop:
#   sudo apt update && sudo apt install -y git
#   git clone --recurse-submodules -b robot-hardening https://github.com/turalaliyev-az/ROS2.git ~/ROS2
#   ~/ROS2/tools/setup_new_laptop.sh [rover-data-....tar.gz]
#
# Installs ROS 2 Jazzy and everything this workspace needs, the robot's Python
# packages (src/rover_web/config/python.lock, into ~/.rover/python), builds the
# workspace, lets this user open the serial ports and the camera, takes the
# robot's data (maps, calibration, tables: `tools/robot_data.sh export` on the
# old laptop), keeps the laptop from suspending and installs the autostart service.
# It asks for the sudo password once. After a failure (no internet, ...) just run it again: every step
# skips what is done already. Needs about 20 GB of disk.
set -euo pipefail
WS="$(cd "$(dirname "$0")/.." && pwd)"
DATA="${1:-}"
# Not set in every shell (su, ssh with a bare command, containers).
export USER="${USER:-$(id -un)}"
step() { echo; echo "=== $*"; }

. /etc/os-release
if [ "${VERSION_ID:-}" != "24.04" ] || [ "$(dpkg --print-architecture)" != "amd64" ]; then
  echo "Needs Ubuntu 24.04 on amd64; this is ${PRETTY_NAME:-?} on $(dpkg --print-architecture)."
  exit 1
fi
if [ "$(id -u)" = 0 ]; then
  echo "Run it as the robot's user, not as root: it asks for sudo itself."; exit 1
fi
if [ -n "$DATA" ]; then
  [ -f "$DATA" ] || { echo "No such file: $DATA"; exit 1; }
  DATA="$(realpath "$DATA")"
fi

# The password once: the downloads and the build outlast sudo's 15 minutes, and
# a prompt nobody answers in time ends the script.
sudo -v
while sleep 60; do sudo -n true || exit; done >/dev/null 2>&1 &
keep_sudo=$!
trap 'kill "$keep_sudo" 2>/dev/null || true' EXIT

step "ROS 2 apt repository"
if ! dpkg -s ros2-apt-source >/dev/null 2>&1; then
  sudo apt-get update
  sudo apt-get install -y curl software-properties-common
  sudo add-apt-repository -y universe
  ver=$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
        | grep -F '"tag_name"' | awk -F'"' '{print $4}')
  [ -n "$ver" ] || { echo "Could not read the ros-apt-source release: no internet?"; exit 1; }
  tmp=$(mktemp -d)
  curl -fL -o "$tmp/ros2-apt-source.deb" \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/$ver/ros2-apt-source_$ver.${UBUNTU_CODENAME}_all.deb"
  sudo apt-get install -y "$tmp/ros2-apt-source.deb"
  rm -rf "$tmp"
else
  echo "there already"
fi

step "ROS 2 Jazzy and build tools"
sudo apt-get update
sudo apt-get install -y ros-jazzy-desktop ros-dev-tools python3-pip git curl avahi-daemon

step "The robot screen's browser (Google Chrome)"
# The full-screen QR code / panel on the robot's own screen (rover-screen.sh).
# Not the snap Chromium: a snap may not use ~/.rover (a hidden folder).
if ! command -v google-chrome >/dev/null; then
  tmp=$(mktemp -d)
  curl -fL -o "$tmp/chrome.deb" https://dl.google.com/linux/direct/google-chrome-stable_current_amd64.deb
  sudo apt-get install -y "$tmp/chrome.deb"
  rm -rf "$tmp"
else
  echo "there already"
fi

step "Workspace dependencies (rosdep)"
[ -e /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init
rosdep update
set +u; source /opt/ros/jazzy/setup.bash; set -u
cd "$WS"
git submodule update --init --recursive
rosdep install --from-paths src --ignore-src -y

step "The robot's Python packages (~/.rover/python, several GB)"
# Always: it completes an install that was cut off, and is quick when all is there.
tools/python_env/robot_pip.sh create-from-lock

step "Build"
# One compiler process takes up to 1.5 GB here (rover_depth 1.44 GB, 2026-12-22)
# and colcon starts one per core in several packages at once: on 8 GB the laptop
# would swap to a standstill. One package at a time, with as many compilers as
# fit at 2 GB each beside 3 GB for the desktop: 8 GB -> 2, 16 GB -> 6.
mem_gb=$(awk '/^MemTotal:/ {printf "%.0f", $2 / 1048576}' /proc/meminfo)
jobs=$(( (mem_gb - 3) / 2 ))
[ "$jobs" -ge 1 ] || jobs=1
[ "$jobs" -le "$(nproc)" ] || jobs=$(nproc)
echo "$mem_gb GB of memory, $(nproc) cores: $jobs compiler(s) at a time"
MAKEFLAGS="-j$jobs" colcon build --executor sequential

step "Serial ports and the camera for $USER"
# ESP32 and lidar are serial ports (group dialout). The RealSense is opened
# over libusb, also when the service starts at boot before anyone logs in.
sudo usermod -aG dialout,video,plugdev "$USER"
rules=/etc/udev/rules.d/99-rover-realsense.rules
if [ ! -e "$rules" ]; then
  echo 'SUBSYSTEMS=="usb", ATTRS{idVendor}=="8086", MODE="0660", GROUP="plugdev"' \
    | sudo tee "$rules" >/dev/null
  sudo udevadm control --reload-rules
  sudo udevadm trigger
fi

step "The robot's data (~/.rover)"
if [ -n "$DATA" ]; then
  tools/robot_data.sh import "$DATA"
elif [ -e "$HOME/.rover/robot.yaml" ]; then
  echo "$HOME/.rover/robot.yaml is there already"
else
  echo "None given: the panel starts with a default robot and no maps."
  echo "  old laptop: tools/robot_data.sh export     new laptop: tools/robot_data.sh import <file>"
fi

step "People-detector model"
model="$HOME/.rover/models/yolo11n.pt"
if [ ! -e "$model" ]; then
  mkdir -p "$(dirname "$model")"
  (cd "$(dirname "$model")" && PYTHONUSERBASE="$HOME/.rover/python" python3 -c \
     "from ultralytics import YOLO; YOLO('yolo11n.pt')")
fi
ls -l "$model"

step "The laptop stays awake"
# A fresh Ubuntu suspends on battery after 15 minutes without a key press, and
# when the lid is closed: the robot would stop on its way.
conf=/etc/systemd/logind.conf.d/rover.conf
if [ ! -e "$conf" ]; then
  sudo mkdir -p "$(dirname "$conf")"
  printf '%s\n' '[Login]' HandleLidSwitch=ignore HandleLidSwitchExternalPower=ignore \
    HandleLidSwitchDocked=ignore | sudo tee "$conf" >/dev/null   # from the next boot on
fi
if command -v gsettings >/dev/null; then
  power=org.gnome.settings-daemon.plugins.power
  gsettings set $power sleep-inactive-battery-type nothing &&
    gsettings set $power sleep-inactive-ac-type nothing &&
    gsettings set org.gnome.desktop.session idle-delay 0 ||   # the screen with the QR code
    echo "Could not change the desktop's settings: switch automatic suspend off by hand (Settings, Power)."
fi

step "Autostart (systemd user service rover)"
src/rover_web/scripts/install_autostart.sh

cat <<EOF

Done. Restart the laptop once: the serial ports and the camera are this
user's only after that, and the robot then starts by itself.
  panel on this laptop : http://localhost:8080
  from a phone         : scan the QR code on the robot's screen
  logs                 : journalctl --user -u rover -f
The QR code comes up after login: switch on automatic login (Settings, Users)
if the robot should show it without a keyboard.
Plug in the ESP32, the lidar and the camera before a test drive.
EOF

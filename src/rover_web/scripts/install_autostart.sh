#!/usr/bin/env bash
# Makes the rover come up by itself on power-on:
#   - systemd user service "rover": motors, sensors, Nav2 and the web panel
#     (starts at boot, before anyone logs in)
#   - systemd user service "rover-wifi": the robot's own Wi-Fi when no known
#     Wi-Fi is around, or always (src/rover_wifi; mode on the panel)
#   - desktop autostart: the full-screen QR code on the robot's screen
#
# Usage: install_autostart.sh            install and enable
#        install_autostart.sh --remove   undo
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd "$HERE/../../.." && pwd)"
UNIT_DIR="$HOME/.config/systemd/user"
AUTOSTART="$HOME/.config/autostart/rover-screen.desktop"

if [ "${1:-}" = "--remove" ]; then
  systemctl --user disable --now rover.service rover-wifi.service 2>/dev/null || true
  rm -f "$UNIT_DIR/rover.service" "$UNIT_DIR/rover-wifi.service" "$AUTOSTART"
  systemctl --user daemon-reload
  echo "Autostart removed."
  exit 0
fi

if [ ! -d "$HOME/.rover/python/lib" ]; then
  echo "The robot's Python packages (~/.rover/python) are missing."
  echo "Create them first: $WS/tools/python_env/robot_pip.sh create-from-local"
  exit 1
fi

mkdir -p "$UNIT_DIR" "$(dirname "$AUTOSTART")"
sed "s|@WS@|$WS|g" "$HERE/rover.service" > "$UNIT_DIR/rover.service"
sed "s|@WS@|$WS|g" "$WS/src/rover_wifi/scripts/rover-wifi.service" > "$UNIT_DIR/rover-wifi.service"
sed "s|@WS@|$WS|g" "$HERE/rover-screen.desktop" > "$AUTOSTART"
chmod +x "$HERE/rover-screen.sh"

# User services normally start at login; linger starts them at boot.
if [ "$(loginctl show-user "$USER" -p Linger --value)" != "yes" ]; then
  loginctl enable-linger "$USER"
fi

systemctl --user daemon-reload
systemctl --user enable rover.service rover-wifi.service
# The Wi-Fi keeper changes nothing while a known Wi-Fi is connected (auto mode).
if [ -x "$WS/install/rover_wifi/lib/rover_wifi/rover_wifi_keeper" ]; then
  systemctl --user restart rover-wifi.service
else
  echo "Build it first (colcon build --packages-select rover_wifi), then: systemctl --user start rover-wifi"
fi
echo "Installed: the rover starts on every boot."
echo "  start now : systemctl --user start rover"
echo "  stop      : systemctl --user stop rover"
echo "  logs      : journalctl --user -u rover -f"
echo "  Wi-Fi     : journalctl --user -u rover-wifi -f   (mode: panel -> Ayarlar)"

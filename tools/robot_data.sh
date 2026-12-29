#!/bin/bash
# Move the robot's own data (kept in ~/.rover, not in git) to another computer.
#
#   tools/robot_data.sh export [file]   ~/.rover -> rover-data-<host>-<date>.tar.gz
#   tools/robot_data.sh import <file>   the archive -> ~/.rover (what was there goes to backups/)
#
# What moves: robot.yaml (sizes, calibration, where the sensors sit), maps,
# tables, taught ways, home and last pose, the people-detector model, the panel's settings
# and the robot's own Wi-Fi. Not the Python packages, logs or backups.
# The archive holds the panel's access key and the robot's Wi-Fi password:
# carry it on a USB stick, never put it on GitHub or in a chat.
set -euo pipefail
ROVER_HOME="${ROVER_HOME:-$HOME/.rover}"
ITEMS=(robot.yaml settings.yaml home.yaml last_pose.yaml maps tables tracks.json points.json table_candidates models
       wifi/config.yaml)

case "${1:-}" in
  export)
    out="$(realpath -m "${2:-$PWD/rover-data-$(hostname)-$(date +%Y%m%d).tar.gz}")"
    cd "$ROVER_HOME"
    [ -e robot.yaml ] || { echo "No robot.yaml in $ROVER_HOME: nothing to export."; exit 1; }
    have=()
    for i in "${ITEMS[@]}"; do [ -e "$i" ] && have+=("$i"); done
    (umask 077; tar -czf "$out" "${have[@]}")
    echo "Exported to $out: ${have[*]}"
    echo "It holds the panel key and the robot's Wi-Fi password: USB stick only."
    ;;
  import)
    in="${2:?usage: $0 import <file>}"
    # Only the names export writes: plain files and folders, no links, nothing
    # outside ~/.rover. The archive could have come from anywhere.
    if tar -tvzf "$in" | cut -c1 | grep -q '[^-d]'; then
      echo "Refusing $in: it holds links or special files."; exit 1
    fi
    while read -r name; do
      case "$name" in /*|*..*) echo "Refusing $in: unexpected path $name"; exit 1 ;; esac
      ok=0
      for i in "${ITEMS[@]}"; do case "$name" in "$i"|"$i"/*) ok=1 ;; esac; done
      [ "$ok" = 1 ] || { echo "Refusing $in: unexpected entry $name"; exit 1; }
    done < <(tar -tzf "$in")
    mkdir -p "$ROVER_HOME"
    if [ -e "$ROVER_HOME/robot.yaml" ]; then
      keep="$ROVER_HOME/backups/before_import_$(date +%Y%m%d_%H%M%S)"
      mkdir -p "$keep"
      (cd "$ROVER_HOME" && for i in "${ITEMS[@]}"; do
         if [ -e "$i" ]; then cp -a --parents "$i" "$keep/"; fi; done)
      echo "What was there is kept in $keep"
    fi
    (umask 077; tar -xzf "$in" -C "$ROVER_HOME" --no-same-owner)
    echo "Imported into $ROVER_HOME"
    if systemctl --user is-active --quiet rover 2>/dev/null; then
      echo "The robot uses it after: systemctl --user restart rover"
    fi
    ;;
  *)
    sed -n 2,11p "$0"; exit 1 ;;
esac

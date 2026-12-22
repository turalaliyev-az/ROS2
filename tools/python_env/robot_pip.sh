#!/bin/bash
# pip for the ROBOT's own Python packages (~/.rover/python), not for ~/.local.
# The rover service runs with PYTHONUSERBASE=~/.rover/python, so `pip install
# --user` for other work (in ~/.local) can no longer change the robot.
#
#   tools/python_env/robot_pip.sh list                 what the robot has
#   tools/python_env/robot_pip.sh install --user X==Y  change it (deliberately)
#   tools/python_env/robot_pip.sh freeze               write the lock file after a change,
#                                                       then rebuild rover_web and run tools/check_all.sh
#   tools/python_env/robot_pip.sh check                 compare with the lock file
#   tools/python_env/robot_pip.sh create-from-local     (new machine) copy ~/.local's packages
#                                                       as the robot's, then `check`
#   tools/python_env/robot_pip.sh create-from-lock      (fresh machine) install the lock file's
#                                                       versions from PyPI (several GB: torch, CUDA)
set -e
export PYTHONUSERBASE="$HOME/.rover/python"
LOCK="$(cd "$(dirname "$0")/../.." && pwd)/src/rover_web/config/python.lock"
case "$1" in
  freeze)
    { echo "# The robot's Python packages (PYTHONUSERBASE=~/.rover/python), as tested."
      echo "# Regenerate after a deliberate change: tools/python_env/robot_pip.sh freeze"
      echo "# ($(date +%F))"
      python3 -m pip freeze --user; } > "$LOCK"
    echo "lock written: $LOCK" ;;
  create-from-local)
    DEST="$PYTHONUSERBASE/lib/python3.12"
    [ -e "$DEST/site-packages" ] && { echo "$DEST/site-packages exists already"; exit 1; }
    mkdir -p "$DEST" && cp -a "$HOME/.local/lib/python3.12/site-packages" "$DEST/"
    echo "copied to $DEST/site-packages" ;;
  create-from-lock)
    DEST="$PYTHONUSERBASE/lib/python3.12"
    [ -e "$DEST/site-packages" ] && { echo "$DEST/site-packages exists already"; exit 1; }
    # Ubuntu 24.04 refuses pip --user without --break-system-packages (PEP 668);
    # it goes to ~/.rover/python, not the system's packages.
    python3 -m pip install --user --break-system-packages --no-warn-script-location -r "$LOCK"
    echo "installed into $DEST/site-packages" ;;
  check)
    python3 -c "
import sys
from rover_web.versions import python_env_problems
p = python_env_problems(sys.argv[1])
print('\n'.join(p) if p else 'robot Python packages match the lock file')
sys.exit(1 if p else 0)" "$LOCK" ;;
  *)
    exec python3 -m pip "$@" ;;
esac

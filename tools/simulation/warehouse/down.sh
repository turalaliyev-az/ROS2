#!/bin/bash
# Stop the warehouse simulation: the warehouse side, the rover's web server
# (it stops its Nav2), the simulated hardware; then anything left that carries
# this simulation's ROVER_HOME. Nothing of the real robot.
W=/home/tural/ROS2/tools/simulation/warehouse
stop() {   # the process group of the named entry in logs/pids
    local pid; pid=$(awk -v n="$1" '$1 == n {print $2}' "$W/logs/pids" 2>/dev/null)
    [ -n "$pid" ] || return
    kill -INT -- -"$pid" 2>/dev/null
    for _ in $(seq "$2"); do kill -0 -- -"$pid" 2>/dev/null || return; sleep 1; done
    kill -KILL -- -"$pid" 2>/dev/null
}
stop warehouse 15
stop web 30
stop lidar 5
stop sim 20
for p in $(pgrep -u "$USER" . | grep -vx -e "$$" -e "$PPID"); do
    tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -qx "ROVER_HOME=$W/home" && kill -KILL "$p" 2>/dev/null
done
# The ROS 2 CLI's daemon for this domain (test tools start it).
for p in $(pgrep -u "$USER" -f "ros2-daemon --ros-domain-id 61"); do kill "$p" 2>/dev/null; done
sleep 1
left=0
for p in $(pgrep -u "$USER" . | grep -vx -e "$$" -e "$PPID"); do
    tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -qx "ROVER_HOME=$W/home" && left=1
done
[ $left = 0 ] && echo "warehouse simulation stopped" || echo "some processes are still running"

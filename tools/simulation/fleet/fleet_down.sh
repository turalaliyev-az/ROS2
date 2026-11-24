#!/bin/bash
# Stop the simulated fleet only: processes carrying a fleet ROVER_HOME; never the real robot.
F=/home/tural/ROS2/tools/simulation/fleet
pids_of() { for p in $(pgrep -f "$1"); do tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -q "^ROVER_HOME=$F/" && echo $p; done; }
for p in $(pids_of rover_web_server); do kill -INT $p; done
for _ in $(seq 30); do [ -z "$(pids_of rover_web_server)" ] && break; sleep 1; done
for p in $(pids_of "ros2 launch $F/fleet_sim.launch.py"); do kill -INT -- -$p 2>/dev/null; done
sleep 4
for p in $(pids_of "loopback_simulator|sim_world_server|fleet_glue|robot_state_publisher|component_container|lifecycle_manager|ros2"); do kill -KILL $p 2>/dev/null; done
echo "fleet stopped"

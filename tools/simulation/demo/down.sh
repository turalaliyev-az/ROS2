#!/bin/bash
# Stop the web server (it stops its Nav2), then the simulated hardware; nothing of the real robot.
for pid in $(pgrep -f "rover_web_server --ros-args -p port:=8090"); do kill -INT $pid 2>/dev/null; done
for _ in $(seq 30); do pgrep -f "port:=8090" > /dev/null || break; sleep 1; done
for pid in $(pgrep -f "ros2 launch /home/tural/ROS2/tools/simulation/demo/sim.launch.py"); do kill -INT -- -$pid 2>/dev/null; done
for _ in $(seq 20); do pgrep -f "/home/tural/ROS2/tools/simulation/demo/sim|loopback_simulator|sim_world_server" > /dev/null || break; sleep 1; done
pkill -KILL -f "port:=8090" 2>/dev/null; pkill -KILL -f "loopback_simulator|sim_world_server|/home/tural/ROS2/tools/simulation/demo/sim_glue" 2>/dev/null
# Anything else left (the people detector, robot_state_publisher, ...): only
# processes carrying the demo's ROVER_HOME, so the real robot's are never touched.
D=/home/tural/ROS2/tools/simulation/demo/home
for p in $(pgrep -f "detector|robot_state_publisher|lifecycle_manager|motor_bridge_node|ekf_node|ros2"); do
    tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -qx "ROVER_HOME=$D" && kill -KILL $p 2>/dev/null
done
pgrep -af "port:=8090|loopback_simulator|sim_world_server|sim_glue" || echo "demo stopped"

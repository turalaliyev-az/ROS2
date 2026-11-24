#!/bin/bash
# Start the simulated robot, place it at (x, y, yaw), then the real web server (port 8090).
# Without arguments the robot starts at its parking spot (home/home.yaml).
source /home/tural/ROS2/tools/simulation/demo/env.sh
cd /home/tural/ROS2/tools/simulation/demo
mkdir -p logs
if [ $# -lt 3 ]; then
    set -- $(python3 -c "import yaml; h = yaml.safe_load(open('home/home.yaml'))['Texnopark']; print(h['x'], h['y'], h['yaw'])")
fi
setsid ros2 launch /home/tural/ROS2/tools/simulation/demo/sim.launch.py > /home/tural/ROS2/tools/simulation/demo/logs/sim.log 2>&1 < /dev/null &
for _ in $(seq 60); do grep -q "Loopback simulator initialized" /home/tural/ROS2/tools/simulation/demo/logs/sim.log && break; sleep 1; done
sleep 2
timeout 10 ros2 topic pub --once /sim_initialpose geometry_msgs/msg/PoseWithCovarianceStamped   "{header: {frame_id: map}, pose: {pose: {position: {x: $1, y: $2}, orientation: {z: $(python3 -c "import math;print(math.sin($3/2))"), w: $(python3 -c "import math;print(math.cos($3/2))")}}}}" > /dev/null 2>&1
setsid ros2 run rover_web rover_web_server --ros-args -p port:=8090 -p start_mode:=navigation > /home/tural/ROS2/tools/simulation/demo/logs/web.log 2>&1 < /dev/null &
for _ in $(seq 30); do curl -fs -o /dev/null http://127.0.0.1:8090/ && break; sleep 1; done
echo "sim + web server up"

#!/bin/bash
# The warehouse with the rover's real software as its floor robot, simulated
# in ROS domain 61 (localhost only).
#   rover       simulated hardware (nav2_loopback_sim in the warehouse map, the
#               people detector) + its real web server, navigation mode:
#               Nav2, AMCL, collision monitor          panel http://localhost:8190
#   warehouse   stacker_sim, warehouse_manager, bay_detector, bay docking
#               server, rover_adapter, RViz           panel http://localhost:8100
# up.sh [launch arguments for warehouse_rover.launch.xml, e.g. auto:=true]
source /home/tural/ROS2/tools/simulation/warehouse/env.sh
cd "$W"
[ -f home/settings.yaml ] || ./setup.sh || exit 1
mkdir -p logs
: > logs/pids

setsid ros2 launch /home/tural/ROS2/tools/simulation/demo/sim.launch.py > logs/sim.log 2>&1 < /dev/null &
echo "sim $!" >> logs/pids
for _ in $(seq 60); do grep -q "Loopback simulator initialized" logs/sim.log && break; sleep 1; done
grep -q "Loopback simulator initialized" logs/sim.log || { echo "the simulator did not start (logs/sim.log)"; exit 1; }
read -r X Y YAW < <(awk '/x:/{x=$2} /y:/ && !/yaw/{y=$2} /yaw:/{w=$2} END{print x, y, w}' home/home.yaml)
QZ=$(awk -v a="$YAW" 'BEGIN{printf "%.6f", sin(a/2)}'); QW=$(awk -v a="$YAW" 'BEGIN{printf "%.6f", cos(a/2)}')
# The lidar: rays cast against the warehouse's exact geometry (the simulator's
# own is cell-sized, too coarse for the bay's 5 cm clearances).
setsid ros2 run warehouse_sim floor_lidar_sim --ros-args \
    --params-file "$(ros2 pkg prefix warehouse_sim)/share/warehouse_sim/config/warehouse.yaml" \
    -p start_x:=$X -p start_y:=$Y -p start_yaw:=$YAW > logs/lidar.log 2>&1 < /dev/null &
echo "lidar $!" >> logs/pids
sleep 2
timeout 10 ros2 topic pub --once /sim_initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
    "{header: {frame_id: map}, pose: {pose: {position: {x: $X, y: $Y}, orientation: {z: $QZ, w: $QW}}}}" > /dev/null 2>&1

setsid ros2 run rover_web rover_web_server --ros-args -p port:=$ROVER_WEB_PORT -p start_mode:=navigation \
    > logs/web.log 2>&1 < /dev/null &
echo "web $!" >> logs/pids
for _ in $(seq 30); do curl -fs -o /dev/null http://127.0.0.1:$ROVER_WEB_PORT/ && break; sleep 1; done
for _ in $(seq 90); do ros2 action list 2>/dev/null | grep -qx /navigate_to_pose && break; sleep 1; done
ros2 action list 2>/dev/null | grep -qx /navigate_to_pose || { echo "Nav2 did not come up (logs/web.log)"; exit 1; }

setsid ros2 launch rover_warehouse warehouse_rover.launch.xml "$@" > logs/warehouse.log 2>&1 < /dev/null &
echo "warehouse $!" >> logs/pids
for _ in $(seq 30); do curl -fs -o /dev/null http://127.0.0.1:$WAREHOUSE_PORT/ && break; sleep 1; done
echo "up: rover panel http://localhost:$ROVER_WEB_PORT (key warehouse-sim-8190), warehouse panel http://localhost:$WAREHOUSE_PORT"

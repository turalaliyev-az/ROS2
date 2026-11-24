#!/bin/bash
# Start three simulated robots (own ROS domain, own Nav2, own web server each), side by side.
F=/home/tural/ROS2/tools/simulation/fleet
rm -rf $F/poses; mkdir -p $F/poses $F/logs
for R in R1 R2 R3; do
  ( source $F/$R/env.sh
    cd $F
    setsid ros2 launch $F/fleet_sim.launch.py > $F/logs/$R.sim.log 2>&1 < /dev/null &
    for _ in $(seq 60); do grep -q "Loopback simulator initialized" $F/logs/$R.sim.log && break; sleep 1; done
    sleep 2
    Q=$(python3 -c "import math,os; a=float(os.environ['START_YAW']); print(math.sin(a/2), math.cos(a/2))")
    timeout 10 ros2 topic pub --once /sim_initialpose geometry_msgs/msg/PoseWithCovarianceStamped       "{header: {frame_id: map}, pose: {pose: {position: {x: $START_X, y: $START_Y}, orientation: {z: ${Q% *}, w: ${Q#* }}}}}" > /dev/null 2>&1
    setsid ros2 run rover_web rover_web_server --ros-args -p port:=$WEB_PORT -p start_mode:=navigation       > $F/logs/$R.web.log 2>&1 < /dev/null &
    echo "$R started (port $WEB_PORT, domain $ROS_DOMAIN_ID)"
  ) &
done
wait

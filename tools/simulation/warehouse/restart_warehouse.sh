#!/bin/bash
# Restart only the warehouse side (stacker_sim, warehouse_manager, the rover
# side nodes, RViz), the rover's software and simulated hardware stay up.
#   restart_warehouse.sh [launch arguments, e.g. auto:=true operator_confirm:=true]
source /home/tural/ROS2/tools/simulation/warehouse/env.sh
cd "$W"
pid=$(awk '$1 == "warehouse" {print $2}' logs/pids 2>/dev/null)
if [ -n "$pid" ]; then
    kill -INT -- -"$pid" 2>/dev/null
    for _ in $(seq 20); do kill -0 -- -"$pid" 2>/dev/null || break; sleep 1; done
    kill -KILL -- -"$pid" 2>/dev/null
    sed -i '/^warehouse /d' logs/pids
fi
# Its nodes must be gone before they start again: one still answering under
# the same name confuses the new lifecycle manager.
for _ in $(seq 20); do pgrep -u "$USER" -f "__node:=bay_docking|__node:=rover_adapter|__node:=stacker_sim" > /dev/null || break; sleep 1; done
setsid ros2 launch rover_warehouse warehouse_rover.launch.xml "$@" > logs/warehouse.log 2>&1 < /dev/null &
echo "warehouse $!" >> logs/pids
for _ in $(seq 30); do curl -fs -o /dev/null http://127.0.0.1:$WAREHOUSE_PORT/ && break; sleep 1; done
echo "warehouse side up: http://localhost:$WAREHOUSE_PORT"

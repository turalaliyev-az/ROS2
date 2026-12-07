#!/bin/bash
# Build the simulated rover's data folder for the warehouse: the robot profile
# of the demo robot (no depth camera in the simulator), the warehouse map drawn
# from warehouse_sim's configuration (the robot's map and the simulator's
# world), its parking spot as home, settings with a simulation-only key.
# Run again when the warehouse layout (warehouse.yaml) or the robot profile changes.
set -e
source /home/tural/ROS2/tools/simulation/warehouse/env.sh
DEMO=/home/tural/ROS2/tools/simulation/demo/home
CONFIG=$(ros2 pkg prefix warehouse_sim)/share/warehouse_sim/config/warehouse.yaml
park() { grep -A20 "^    floor:" "$CONFIG" | grep -m1 "^ *$1:" | awk '{print $2}'; }

rm -rf "$ROVER_HOME" "$W/world"
mkdir -p "$ROVER_HOME/maps" "$ROVER_HOME/tables" "$W/world" "$W/logs" "$ROVER_BATTERY_DIR"
grep -q "^ *enabled: false" <(grep -A6 "^camera:" "$DEMO/robot.yaml") || {
    echo "the demo robot profile has the depth camera enabled: run tools/simulation/setup_homes.py" >&2
    exit 1
}
cp "$DEMO/robot.yaml" "$ROVER_HOME/robot.yaml"
"$(ros2 pkg prefix warehouse_sim)/lib/warehouse_sim/warehouse_map_gen" "$CONFIG" "$ROVER_HOME/maps/Warehouse"
"$(ros2 pkg prefix warehouse_sim)/lib/warehouse_sim/warehouse_map_gen" "$CONFIG" "$W/world/Warehouse" > /dev/null
cat > "$ROVER_HOME/home.yaml" <<YAML
Warehouse:
  x: $(park park_x)
  y: $(park park_y)
  yaw: 1.5708
YAML
# The demo's settings (already simulation-only), on the warehouse map.
sed -e 's/^access_key:.*/access_key: warehouse-sim-8190/' -e 's/^active_map:.*/active_map: Warehouse/' \
    -e 's/^auto_home:.*/auto_home: false/' -e 's/^table_approach:.*/table_approach: false/' \
    /home/tural/ROS2/tools/simulation/demo/home/settings.yaml > "$ROVER_HOME/settings.yaml"
echo 90 > "$ROVER_BATTERY_DIR/capacity"
echo Discharging > "$ROVER_BATTERY_DIR/status"
echo "warehouse rover home ready: $ROVER_HOME"

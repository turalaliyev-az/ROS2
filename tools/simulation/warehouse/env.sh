# The warehouse simulation's environment: its own ROS domain, localhost only,
# its own robot data folder - the real robot is never touched.
W=/home/tural/ROS2/tools/simulation/warehouse
export PYTHONUSERBASE=$HOME/.rover/python   # the robot's own Python packages
export ROS_DOMAIN_ID=61 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
# UDP only: a process killed while writing into a shared-memory port leaves
# it locked and its owner (Nav2 once) deaf; test tools come and go here.
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
export ROVER_HOME=$W/home ROVER_BATTERY_DIR=$W/battery ROS_LOG_DIR=$W/ros_log
export PYTHONUNBUFFERED=1 RCUTILS_COLORIZED_OUTPUT=0
export SIM_WORLD=$W/world/Warehouse.yaml
export SIM_SCAN_TOPIC=sim_scan_unused   # the lidar is warehouse_sim floor_lidar_sim (exact geometry)
export ROVER_WEB_PORT=8190 WAREHOUSE_PORT=8100
source /opt/ros/jazzy/setup.bash
source /home/tural/ROS2/install/setup.bash

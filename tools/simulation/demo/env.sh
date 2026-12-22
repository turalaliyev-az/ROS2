export PYTHONUSERBASE=$HOME/.rover/python   # the robot's own Python packages
export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROVER_HOME=/home/tural/ROS2/tools/simulation/demo/home ROVER_BATTERY_DIR=/home/tural/ROS2/tools/simulation/demo/battery ROS_LOG_DIR=/home/tural/ROS2/tools/simulation/demo/ros_log PYTHONUNBUFFERED=1 RCUTILS_COLORIZED_OUTPUT=0
source /opt/ros/jazzy/setup.bash
source /home/tural/ROS2/install/setup.bash
# A build not installed yet (colcon --install-base elsewhere), tried here first.
if [ -n "$SIM_OVERLAY" ]; then source "$SIM_OVERLAY/setup.bash"; fi

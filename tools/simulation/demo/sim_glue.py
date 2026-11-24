"""
Glue between nav2_loopback_sim and the robot's interfaces.

- /wheel_odom at 20 Hz (motor_bridge's heartbeat; the sim publishes /odom only
  while cmd_vel arrives).
- /scan from the sim's /sim_scan_raw with angle_max matching the number of
  rays (the sim's is off by one ray, which slam_toolbox rejects).
"""
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def main():
    rclpy.init()
    node = rclpy.create_node('sim_glue')
    odom_pub = node.create_publisher(Odometry, 'wheel_odom', 10)
    scan_pub = node.create_publisher(LaserScan, 'scan', qos_profile_sensor_data)
    latest = {'odom': Odometry()}
    latest['odom'].header.frame_id = 'odom'

    def on_odom(msg):
        latest['odom'] = msg

    def tick():
        msg = latest['odom']
        msg.header.stamp = node.get_clock().now().to_msg()
        odom_pub.publish(msg)

    def on_scan(msg):
        msg.angle_max = msg.angle_min + (len(msg.ranges) - 1) * msg.angle_increment
        scan_pub.publish(msg)

    node.create_subscription(Odometry, 'odom', on_odom, 10)
    node.create_subscription(LaserScan, 'sim_scan_raw', on_scan, qos_profile_sensor_data)
    node.create_timer(0.05, tick)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()

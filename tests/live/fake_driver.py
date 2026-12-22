"""A LiDAR driver with one chosen fault: ok, slow (sensor at 5 Hz), cpu (decoding too slow), skip (drops 40 %). Promises 10 Hz."""
import array
import random
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2

mode = sys.argv[1]
rclpy.init()
node = rclpy.create_node("lidar_driver")
node.declare_parameter("lidar_mode", mode)
node.declare_parameter("password", "hunter2")
pub = node.create_publisher(PointCloud2, "/points", qos_profile_sensor_data)
msg = PointCloud2(height=1, width=6250, point_step=16, row_step=100_000)
msg.data = array.array("B", bytes(100_000))
random.seed(1)
due = time.monotonic()
while rclpy.ok():
    msg.header.stamp = node.get_clock().now().to_msg()
    if mode == "cpu":
        end = time.monotonic() + 0.24
        while time.monotonic() < end:
            pass
    if not (mode == "skip" and random.random() < 0.4):
        pub.publish(msg)
    due = max(due + (0.2 if mode == "slow" else 0.1), time.monotonic() - 0.05)
    end = due
    while (left := end - time.monotonic()) > 0:
        rclpy.spin_once(node, timeout_sec=left)

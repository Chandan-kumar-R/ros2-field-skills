"""Tests for processing_node.py: the logic alone, then the node through real topics.

Run with a sourced ROS 2 environment: python3 -m pytest test_processing_node.py
"""
import time

import numpy as np
import pytest
import rclpy
from processing_node import RangeFilter, process
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField


def cloud(xyz, sec=100, nanosec=5):
    data = np.asarray(xyz, "<f4")
    msg = PointCloud2(height=1, width=len(data), point_step=12, row_step=12 * len(data), data=data.tobytes())
    msg.fields = [PointField(name=n, offset=4 * i, datatype=7, count=1) for i, n in enumerate("xyz")]
    msg.header.stamp.sec, msg.header.stamp.nanosec, msg.header.frame_id = sec, nanosec, "lidar"
    return msg


def test_keeps_only_points_in_range():
    out = process(cloud([[0.1, 0, 0], [3, 4, 0], [200, 0, 0], [np.nan, 0, 0]]), 0.5, 100.0)
    assert np.frombuffer(out.data, "<f4").tolist() == [3, 4, 0]


def test_rejects_cloud_without_xyz():
    msg = cloud([[1, 0, 0]])
    msg.fields = msg.fields[:2]
    with pytest.raises(ValueError):
        process(msg, 0.5, 100.0)


@pytest.mark.parametrize("reliability", [ReliabilityPolicy.BEST_EFFORT, ReliabilityPolicy.RELIABLE])
def test_node_receives_from_any_driver_and_keeps_the_stamp(reliability):
    rclpy.init()
    executor = SingleThreadedExecutor()
    node, driver = RangeFilter(), rclpy.create_node("driver")
    try:
        got = []
        pub = driver.create_publisher(PointCloud2, "points_in", QoSProfile(depth=5, reliability=reliability))
        driver.create_subscription(PointCloud2, "points_out", got.append, 10)
        executor.add_node(node)
        executor.add_node(driver)
        end = time.monotonic() + 10
        while not got and time.monotonic() < end:
            pub.publish(cloud([[1, 0, 0]]))
            executor.spin_once(timeout_sec=0.1)
        assert got, "no output: check QoS and topic names"
        stamp = got[0].header.stamp
        assert (stamp.sec, stamp.nanosec, got[0].header.frame_id) == (100, 5, "lidar")
    finally:
        node.destroy_node()
        driver.destroy_node()
        rclpy.shutdown()

#!/usr/bin/env python3
"""Range filter for point clouds: a minimal pattern for a node that turns one sensor message into another.

Copy it and replace process(). What it gets right, and what is usually wrong:
- Output keeps the input's header, so downstream fusion, TF and evaluation use measurement time, not now().
- Best effort input matches both best effort and reliable publishers. Reliable input would match only reliable ones.
- Parameters are declared with limits and read once, so a typo fails at start and not in the field.
- Bad input is dropped with a throttled reason instead of crashing or going silent.
"""
import numpy as np
import rclpy
from rcl_interfaces.msg import FloatingPointRange, ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2


def process(msg, min_range, max_range):
    """Pure function (no ROS graph needed), so it can be unit tested and run on a bag offline."""
    offsets = {f.name: f.offset for f in msg.fields if f.datatype == 7}  # 7 = FLOAT32
    if not {"x", "y", "z"} <= offsets.keys():
        raise ValueError("cloud has no float32 x, y, z")
    order = ">f4" if msg.is_bigendian else "<f4"
    n = msg.width * msg.height
    raw = np.frombuffer(msg.data, np.uint8)
    if msg.row_step != msg.width * msg.point_step:
        raw = raw.reshape(msg.height, msg.row_step)[:, : msg.width * msg.point_step]
    points = raw.reshape(n, msg.point_step)
    xyz = np.stack([np.ascontiguousarray(points[:, offsets[a]:offsets[a] + 4]).view(order)[:, 0] for a in "xyz"], 1)
    r = np.linalg.norm(xyz, axis=1)
    kept = points[(r >= min_range) & (r <= max_range)]  # NaN compares false, so invalid points go too

    out = PointCloud2()
    out.header = msg.header  # measurement time and frame
    out.fields, out.is_bigendian, out.point_step = msg.fields, msg.is_bigendian, msg.point_step
    out.height, out.width, out.row_step = 1, len(kept), len(kept) * msg.point_step
    out.is_dense, out.data = True, kept.tobytes()
    return out


class RangeFilter(Node):
    def __init__(self):
        super().__init__("range_filter")

        def meters(name, default):
            limits = ParameterDescriptor(floating_point_range=[FloatingPointRange(from_value=0.0, to_value=1000.0)])
            return self.declare_parameter(name, default, limits).value

        self.min_range, self.max_range = meters("min_range", 0.5), meters("max_range", 100.0)
        if self.min_range >= self.max_range:
            raise ValueError("min_range must be below max_range")
        self.pub = self.create_publisher(PointCloud2, "points_out", 10)
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(PointCloud2, "points_in", self.on_cloud, qos)

    def on_cloud(self, msg):
        try:
            self.pub.publish(process(msg, self.min_range, self.max_range))
        except ValueError as e:
            self.get_logger().error(f"dropped cloud: {e}", throttle_duration_sec=5.0)


def main():
    rclpy.init()
    node = None
    try:
        node = RangeFilter()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

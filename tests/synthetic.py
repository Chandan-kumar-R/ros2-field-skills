"""Make bags and trajectories with one known fault each. No ROS needed."""
import shutil
from pathlib import Path

import numpy as np
from rosbags.rosbag2 import StoragePlugin, Writer
from rosbags.typesys import Stores, get_typestore

STORE = get_typestore(Stores.ROS2_HUMBLE)
T = STORE.types
T0 = 1.78e9


def stamp(t):
    ns = int(round(t * 1e9))
    return T["builtin_interfaces/msg/Time"](sec=ns // 10**9, nanosec=ns % 10**9)


def make_bag(path, imu_offset=0.0, lidar_offset=0.0, lidar_drift=0.0, drop=0.0, unit="ns", field="t", gravity=9.81,
             imu_hz=200, step_back=False, still_start=True, mcap=False, duration=30):
    """An IMU on /imu/data and a 10 Hz scan-start-stamped LiDAR on /points."""
    path = Path(path)
    shutil.rmtree(path, ignore_errors=True)
    rng = np.random.default_rng(0)
    header, vec = T["std_msgs/msg/Header"], T["geometry_msgs/msg/Vector3"]
    events = []
    for i in range(int(duration * imu_hz)):
        t = i / imu_hz
        moving = 0 if still_start and t < 5 else 1
        acc = np.array([0, 0, gravity]) + rng.normal(0, 0.02, 3) + moving * np.array([np.sin(3 * t), np.cos(2 * t), 0.3])
        gyr = rng.normal(0, 0.002, 3) + moving * np.array([0.1, 0.1, 0.5]) * np.sin(2 * t)
        shift = -1.0 if step_back and i == imu_hz * 20 else 0.0
        events.append((T0 + t + 0.001 + rng.exponential(0.0005), "/imu/data", T["sensor_msgs/msg/Imu"](
            header=header(stamp=stamp(T0 + t + imu_offset + shift), frame_id="imu"),
            orientation=T["geometry_msgs/msg/Quaternion"](x=0.0, y=0.0, z=0.0, w=1.0),
            orientation_covariance=np.array([-1.0] + [0.0] * 8),
            angular_velocity=vec(*map(float, gyr)), angular_velocity_covariance=np.zeros(9),
            linear_acceleration=vec(*map(float, acc)), linear_acceleration_covariance=np.zeros(9))))
    n, period = 2048, 0.1
    scale, dtype, code = {"ns": (1e9, "<u4", 6), "us": (1e6, "<f4", 7), "s": (1.0, "<f4", 7)}[unit]
    for i in range(int(duration / period)):
        if rng.random() < drop:
            continue
        t = i * period
        pts = np.zeros(n, dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), (field, dtype)])
        pts["x"], pts[field] = 5, np.linspace(0, period * 0.999, n) * scale
        fields = [T["sensor_msgs/msg/PointField"](name=name, offset=4 * j, datatype=code if j == 3 else 7, count=1)
                  for j, name in enumerate(["x", "y", "z", field])]
        events.append((T0 + t + period + 0.01 + rng.exponential(0.002), "/points", T["sensor_msgs/msg/PointCloud2"](
            header=header(stamp=stamp(T0 + t + lidar_offset + lidar_drift * t), frame_id="lidar"), height=1, width=n,
            fields=fields, is_bigendian=False, point_step=16, row_step=16 * n,
            data=np.frombuffer(pts.tobytes(), np.uint8), is_dense=True)))
    events.sort(key=lambda e: e[0])
    with Writer(path, version=8, storage_plugin=StoragePlugin.MCAP if mcap else StoragePlugin.SQLITE3) as w:
        conn = {"/imu/data": w.add_connection("/imu/data", "sensor_msgs/msg/Imu", typestore=STORE),
                "/points": w.add_connection("/points", "sensor_msgs/msg/PointCloud2", typestore=STORE)}
        for t, topic, msg in events:
            w.write(conn[topic], int(t * 1e9), STORE.serialize_cdr(msg, conn[topic].msgtype))
    return path


def euler_to_quat(yaw, pitch, roll):
    cy, sy, cp, sp, cr, sr = (f(a / 2) for a in (yaw, pitch, roll) for f in (np.cos, np.sin))
    return np.stack([sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
                     cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy], 1)


def make_run(folder, offset=2.0, lever=(-0.25, 0.08, 0.40), clock_rate=1.0, constant=False):
    """A ground robot with drifting odometry, and a reference that tracks a marker on the robot, on its own clock."""
    folder, rng, dt = Path(folder), np.random.default_rng(1), 0.1
    t = np.arange(0, 300, dt)
    v = np.ones_like(t) if constant else np.convolve((np.sin(t / 17) > -0.6) * (1 + 0.4 * np.sin(t / 5)), np.ones(15) / 15, "same")
    turn = 0 * t if constant else 0.25 * np.sin(t / 11) + 0.15 * np.sin(t / 3.7)
    yaw = np.cumsum(turn) * dt
    p = np.c_[np.cumsum(v * np.cos(yaw)), np.cumsum(v * np.sin(yaw)), 0.02 * np.cumsum(np.sin(t / 40))] * dt
    q = euler_to_quat(yaw, 0.06 * np.sin(t / 3.3), 0.05 * np.sin(t / 2.1))
    x, y, z, w = q.T
    rot = np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
                    2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
                    2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], 1).reshape(-1, 3, 3)
    dist = np.cumsum(v) * dt
    odom = p + np.c_[0.002 * dist, 0 * t, 0.001 * dist] + rng.normal(0, 0.01, p.shape)
    np.savetxt(folder / "est.tum", np.c_[T0 + t, odom, q], fmt="%.9f")
    marker = p + rot @ np.array(lever)
    c, s = np.cos(0.7), np.sin(0.7)
    world = marker @ np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]).T + [500000.0, 4000000.0, 100.0]  # large map coordinates
    seen = rng.random(len(t)) < 0.4  # irregular samples
    np.savetxt(folder / "ref.txt", np.c_[T0 + t * clock_rate + offset, world + rng.normal(0, 0.003, p.shape)][seen], fmt="%.6f")
    return folder / "ref.txt", folder / "est.tum"

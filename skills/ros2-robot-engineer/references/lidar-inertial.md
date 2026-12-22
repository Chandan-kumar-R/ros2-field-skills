# LiDAR-inertial odometry

For other methods, and for the checks that work on any package, read `odometry-and-slam.md` first. The five packages in the table are the ones whose source we read. Everything outside that table applies to every LiDAR-inertial system.

Contents: requirements, per-package behaviour, extrinsics, symptom table, tuning order, choosing a package.

## What every LIO system needs

1. LiDAR and IMU stamps from one clock. Aim for a few milliseconds. At 1 rad/s, 20 ms of offset puts a point at 20 m wrong by 0.4 m.
2. A time per point, in the unit and reference the package expects.
3. IMU at 100 Hz or more (200+ is better), in m/s^2 and rad/s, without gaps.
4. The LiDAR-IMU rotation right to about a degree, in the direction the package expects.
5. A still start, usually 2 to 5 s, unless the package says otherwise. Gravity and gyro bias are estimated there.

`scripts/bag_doctor.py` checks 1 (coarsely), 2, 3 and 5, and prints the gravity axis for 4.

## Examples: how five packages behave (read from source, December 2026: verify on the installed branch)

Use it as a list of what can differ. For another package, find the same six rows with the black box check.

| | FAST-LIO (`ROS2` branch) | fast_LIMO (`ros2-humble`) | LIO-SAM (`ros2`) | KISS-ICP | RKO-LIO |
|---|---|---|---|---|---|
| Uses IMU | 6-axis | 6-axis | **9-axis** (needs orientation) | no | 6-axis |
| Cloud subscription | sensor data (best effort) | **reliable**, depth 1 | best effort | sensor data | sensor data |
| IMU subscription | **reliable**, depth 10 | **reliable**, depth 1000 | best effort | none | sensor data |
| Odometry stamp | end of scan, sensor time | **node clock `now()`** | sensor time | input header | sensor time |
| Point time | `timestamp_unit`: 0 s, 1 ms, 2 us, 3 ns | fixed by `sensor_type`: Ouster `t` uint32 ns, Velodyne `time` float32 s, Hesai/Livox `timestamp` float64 | `time`, seconds within the scan, plus `ring` | any of `t`, `time`, `timestamp`, `time_stamp`, normalised | detected, override with `lidar_timestamps.*` |
| Extrinsic | LiDAR pose in the IMU frame | both sensors in `base_link` | separate rotation for gyro/accel and for orientation | base to LiDAR TF | TF or both to base |

Consequences worth checking first:

- **A reliable subscriber never matches a best-effort publisher.** `ouster-ros` publishes best effort unless `use_system_default_qos` is true. With default settings FAST-LIO then gets clouds but no IMU, and fast_LIMO gets neither. The only trace is one "incompatible QoS" warning at start. Set `use_system_default_qos: true` on the driver, or change the subscription.
- **Some packages stamp odometry and TF with the node clock** (in the table: fast_LIMO). Replayed without `use_sim_time:=true`, every pose gets today's wall time and cannot be matched to ground truth. Even with sim time, stamps follow the `/clock` rate and include processing delay. Measured on Humble with a small node that stamps this way: the default `--clock` (40 Hz) gave 223 different stamps for 555 messages, plus zeros before the first `/clock` arrived. `--clock 1000` gave 840 for 841. For evaluation use that and drop zero stamps, or change the node to use the time of its state.
- **Built-in time offset options** (fast_LIMO `time_offset`, on by default) shift scans to fit the newest IMU sample. They hide real sync faults, so switch them off once the sensors share a clock.
- **FAST-LIO `time_sync_en`** is a crude software sync. Its README says to use it only when external sync is impossible. `time_offset_lidar_to_imu` is subtracted from IMU stamps: positive means the IMU clock is ahead.
- **LIO-SAM cannot use the IMU inside an Ouster**, which has no orientation output.

## Extrinsics: direction is the usual mistake

Test with gravity instead of reading the config twice. Rotate the resting accelerometer vector with the configured IMU rotation into the base frame: it must come out as about +9.81 on z. That proves roll and pitch but says nothing about yaw. For yaw, turn the robot slowly on the spot: walls that double or fan out point to yaw error or time offset. Separate those two by turning in both directions at two speeds: a time offset gives an error that grows with speed and flips with direction, a wrong extrinsic gives the same angle at any speed.

Keep online extrinsic estimation off until the initial value is close. On a planar robot, vertical translation and part of the rotation are not observable, so the estimate wanders and looks like slow drift.

## Symptoms

| Symptom | Most likely | Test |
|---|---|---|
| Diverges in the first seconds | Moving start, accel in g, gravity on the wrong axis | `bag_doctor.py` IMU lines |
| "IMU and LiDAR not Synced" (FAST-LIO) | More than 10 s between streams | Clock domain lines |
| Smears only in turns | Point time unit, offset under 100 ms, extrinsic yaw | Turn test above |
| Jumps at regular intervals | Dropped scans, `/clock` conflict, buffer cleared by backwards stamps | Gap and backwards findings |
| Slow z drift outdoors | Few ground points, vertical field of view, accel bias, long flat areas | Compare z with ground truth over distance |
| Slides along a corridor or open field | Geometry does not constrain that direction | Check whether error is only along one axis. No tuning fixes missing geometry: add wheel or leg odometry, or GNSS |
| Fine on the bag, worse live | CPU overload, dropped scans, QoS | Output rate against input rate |
| Legged robot bounces or diverges | Foot-strike shocks saturate the IMU, or a soft mount | Look for clipped accel peaks, fix the mount before the noise values |

## Tuning order, once layers 1 to 5 pass

Use one fixed bag, one change at a time, and record ATE and runtime.

1. Minimum range (blind zone) so the robot does not map itself, and maximum range.
2. Voxel size: about 0.5 m outdoors, 0.1 to 0.25 m indoors, as starting points.
3. Point decimation, until processing takes less than half a scan period on the target computer.
4. Measurement and IMU noise. Raise accelerometer noise for vibration.
5. Map size and plane threshold, only for a specific visible failure.

## Choosing a package

- No IMU, or an IMU you do not trust: KISS-ICP. Good baseline in every comparison.
- Want few parameters, 6-axis IMU: RKO-LIO.
- High rate output, 6-axis IMU, solid-state or spinning LiDAR: FAST-LIO or fast_LIMO.
- Loop closure and GPS factors, 9-axis IMU available: LIO-SAM.

Pure odometry drifts without bound. If the need is a consistent map or a global position, plan loop closure or GNSS instead of tuning odometry. Check licences before a commercial project, since several of these are GPL.

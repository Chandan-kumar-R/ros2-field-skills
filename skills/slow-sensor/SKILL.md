---
name: slow-sensor
description: Use when a sensor driver or any ROS 2 topic runs slower than it should. A LiDAR, camera, depth camera, radar or IMU that promises 10, 30 or 200 Hz in its datasheet, SDK or driver README and gives less in ROS 2; ros2 topic hz lower than configured; stuttering or late images and point clouds; frames lost in a bag, on another computer or when more nodes subscribe. Also when choosing between Fast DDS, Cyclone DDS and Zenoh, or tuning DDS for large messages.
compatibility: The probe needs a sourced ROS 2 environment with rclpy on Linux.
---

# Slow sensor: the driver promises 30 Hz and gives 9

There are many possible causes: sensor settings, cable, CPU, driver code, DDS buffers, network. Listing them does not help. **Two measurements separate them**, and most fixes that people try first (another middleware, a faster computer) only help for one of them.

## 1. Check the promise

The number in a README is a maximum for one mode. Before searching for a fault, find the rate for **this** configuration:

- Resolution, lidar mode, depth mode, number of returns, HDR and filters all change it. Read the value from the device, not from the launch file: a rejected setting often falls back silently.
- Exposure limits a camera: 50 ms of exposure cannot give more than 20 Hz. Auto exposure in a dark room does this without telling anyone.
- Compute the bandwidth: width x height x bytes x rate. 1920x1080 RGB at 30 Hz is 187 MB/s, more than USB 2 (about 40 MB/s in practice) or gigabit Ethernet (about 115 MB/s) can carry.

## 2. Probe on the driver's computer

```bash
python3 scripts/rate_probe.py /points --expect 10
```

`ros2 topic hz` is fine for the rate itself. It cannot say whether frames were never made or were lost, and that decides everything that follows.

| Verdict | Meaning | Go to |
|---|---|---|
| `OK HERE` | The driver keeps its promise | Step 3 |
| `SLOW SOURCE` | Stamps are far apart. The frames were never made | Step 4. DDS is **not** the cause, so do not touch it |
| `BACKLOG` | All frames arrive, later and later | Step 4, the slow step in the driver |
| `LOST` | Stamps show the full rate, frames are absent | Step 5 |

This relies on stamps from the sensor or from the moment of capture. If a driver stamps at publish time, a slow driver and a slow sensor look the same, but loss is still visible.

## 3. Probe on the computer that uses the data

Fine there too? Then the consumer is slow: its callback takes longer than the frame period, or its QoS queue is short. Slow only there? The network between them: step 5.

## 4. The frames were never made: sensor, cable, CPU or driver

Work in this order and stop at the first that explains the number.

1. **Without ROS.** Run the vendor's viewer or SDK example with the same mode, with the ROS driver stopped. Also slow there: sensor mode, exposure, cable, power or firmware, and nothing in ROS can fix it. Useful: `v4l2-ctl --stream-mmap --stream-count=300`, or count packets of a network LiDAR with `tcpdump`.
2. **The link.** `lsusb -t` shows the real USB speed: 480M means USB 2, whatever the port promises. Two cameras on one hub share it. For Ethernet: `ethtool <if>` for the speed, and the MTU if the camera needs jumbo frames.
3. **One full CPU thread.** The probe names threads near 100 % of one core. Total CPU can read 15 % while the only thread that matters is full. Look for decoding (MJPEG, H.264), colour conversion, debayering, building a point cloud and image rectification. Fixes, cheapest first: publish the native format, switch off outputs nobody uses, release build, hardware decoding, a lighter mode, then a faster computer.
4. **The computer is holding back.** Jetson power mode, CPU governor `powersave`, heat throttling (watch the clock over ten minutes), or other nodes on the same cores. Test: stop everything except the driver. If the rate returns, it is load.
5. **Driver code.** A `publish()` in the SDK's capture callback blocks the next frame. Test: does the rate drop when a subscriber is added? Then publish from another thread, or load the driver and its consumer as components in one process with intra-process communication.

## 5. The frames were made and then lost: transport

Read `references/middleware.md`. In short, for messages above about 0.5 MB:

1. **Loss on the driver's own computer:** enlarge the shared memory of Fast DDS with `assets/fastdds_large_messages.xml`. In our test on Humble that took the loss from about 76 % to 0 %.
2. **Loss only between computers:** kernel receive buffer and fragment settings, then the link itself. Do not send raw clouds or images over Wi-Fi.
3. **Then** try another middleware, and compare with the same probe.

Making the topic reliable is not a fix for loss. It can turn missing frames into late frames and slow down the driver.

## 6. Prove it

Change one thing. Run the same probe with the same `--expect`. Report the rate, absent share and delay before and after, with the full robot stack running, for at least a minute if heat may play a role. A rate that is right in a test with only the driver says nothing about the robot.

If the sensor cannot reach the rate in this mode, say so and give the choice: a lighter mode, or a system designed for the real rate. Downstream nodes such as odometry and trackers often need a steady rate more than a high one.

Worked before at the full rate? Use the `good-monday` skill to list what changed.

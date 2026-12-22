# Time

Contents: the three stamps, many hosts, sensors, simulated time and replay, TF errors.

## Three different times

- **Measurement time:** when the photon or acceleration was sampled. This belongs in `header.stamp`.
- **Receive time:** when the driver got the packet. Adds transport delay and jitter.
- **Record time:** when the bag wrote it. Useful only to diagnose the other two.

A node that processes data must copy the input's `header.stamp`, not call `now()`. Search for `now()` in the publishing code of anything whose output is fused, evaluated or used in TF.

`bag_doctor.py` reports record time minus header. Reading it:

| Pattern | Meaning |
|---|---|
| Constant 1 to 20 ms | Healthy small message |
| About one scan period plus a few ms | Healthy cloud stamped at scan start |
| Negative | The sensor or its host is ahead of the recorder |
| Close to -37 s | PTP grandmaster in TAI, not converted to UTC |
| Close to +37 s | The source already sends UTC and the driver subtracts 37 s as well |
| Close to -18 s | GPS time, not converted |
| Around 1e9 s | Sensor uptime, no sync at all |
| Grows steadily | Clock drift, or processing slower than real time |

The leap second difference (37 s TAI-UTC) can change, so check the current value.

## Several computers

NTP over the internet is not enough: the hosts must agree with each other, even offline. Pick one host as the server.

```bash
# /etc/chrony/chrony.conf on the server
local stratum 10
allow 192.168.1.0/24            # your robot network
# on every client
server 192.168.1.10 iburst prefer minpoll 2 maxpoll 4
makestep 0.1 3                  # step only during the first 3 updates, slew afterwards
```

```bash
chronyc tracking                # "System time" is the current error
chronyc sources -v              # the server should be marked ^*
```

Aim below 1 ms on wired Ethernet. Wi-Fi is worse and varies. Disable `systemd-timesyncd` so two daemons do not fight. Start ROS nodes after sync is reached. Boards without a battery-backed clock boot with a wrong date and then jump.

## Sensors

Best to worst: hardware PPS trigger, PTP (IEEE 1588) with hardware timestamps, driver receive time.

- **PTP:** run `ptp4l` on the interface facing the sensor, and `phc2sys` to tie the network card clock to the system clock. Hardware timestamp support: `ethtool -T eth0`. Unmanaged switches without PTP support add jitter.
- **Ouster `timestamp_mode`:** `TIME_FROM_INTERNAL_OSC` is uptime. `TIME_FROM_PTP_1588` is right with a working grandmaster. `TIME_FROM_SYNC_PULSE_IN` needs PPS wiring. `TIME_FROM_ROS_TIME` uses arrival of the first packet: good enough for slow robots, adds jitter. In PTP mode the driver applies `ptp_utc_tai_offset`, default -37 s, which assumes a TAI grandmaster. If yours sends UTC, set it to 0.
- **LiDAR and IMU from different devices** need the same source. Syncing only one of them makes things worse, not better.
- **Offsets below one scan** must be estimated from motion, for example with LI-Init, or by correlating gyro rate with the rotation rate of LiDAR-only odometry (KISS-ICP) on a segment with sharp turns.

A constant, known offset can be corrected in configuration. A drifting one cannot.

## Simulated time and replay

```bash
ros2 bag play <bag> --clock 1000 --topics <raw sensor topics> /tf_static
ros2 launch ... use_sim_time:=true
ros2 param get /<node> use_sim_time      # check every node, launch files often miss one
```

- Exclude `/clock`, and exclude `/tf` published by the node being tested. Otherwise recorded and new values mix.
- `/tf_static` is latched. Starting mid-bag with `--start-offset` can lose it: publish it separately.
- Nodes started before the first `/clock` message have time 0. Start the player paused (`-p`), then the nodes, then resume.
- Looping (`-l`) sends time backwards. Estimators and TF buffers reset or refuse the data.
- A replay faster than the node can process drops data silently. Compare message counts in and out.

## TF errors

| Message | Usual cause |
|---|---|
| "extrapolation into the future" | The transform arrives later than the data, or the publishing host's clock is behind |
| "extrapolation into the past" | The data is older than the buffer: wrong clock, or a backlog |
| "TF_OLD_DATA" | Two publishers, a looped bag, or a clock step |
| Works on one host, fails on another | Clock skew |

Raising `transform_tolerance` is reasonable for tens of milliseconds of real latency. If it needs more than about 0.2 s, find the skew instead: the tolerance makes the robot act on an old pose.

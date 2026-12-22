# Transport and load

Contents: no data, low rate, large messages, several hosts, cameras, embedded computers.

## No data

```bash
ros2 launch ... 2>&1 | grep -i "incompatible QoS"      # logged once at start, easily missed. The driver logs it too
ros2 topic info -v /topic       # compare reliability and durability of every publisher and subscriber
ros2 doctor --report | head -40
echo $ROS_DOMAIN_ID $RMW_IMPLEMENTATION
```

| Publisher | Subscriber | Result |
|---|---|---|
| Best effort | Reliable | **No data** |
| Reliable | Best effort | Works |
| Volatile | Transient local | **No data** |
| Transient local | Volatile | Works, without old messages |

`ros2 topic echo` adapts its QoS to the publisher, so "echo works" does not prove that your node can receive. Override QoS in replay with `ros2 bag play --qos-profile-overrides-path qos.yaml`.

## Rate lower than expected

The `slow-sensor` skill has a probe that separates a slow source from lost messages. Without it:

Measure in this order to find where it is lost: the sensor's own rate, the publisher host, the consumer host, then inside the callback.

- `ros2 topic hz` decodes every message in Python. It kept up with 6 MB messages at 60 Hz in our test, but on a slow or busy computer check its own CPU use before trusting a low number.
- Low on both hosts: driver or sensor. Low only on the consumer: network or QoS. Right rate but late output: a slow callback. Check for work on a single-threaded executor.
- **Cameras:** list what the device really offers with `v4l2-ctl --list-formats-ext`. Raw YUYV over USB 2 cannot carry high resolution at 30 fps. MJPEG can, but decoding and colour conversion on the CPU can halve the rate. Check for one core at 100 %, then use a hardware decoder or publish the native format. Auto exposure in low light also lowers the frame rate.

## Large messages (clouds, images)

From the ROS 2 DDS tuning guide. Apply on every host, test, then make permanent in `/etc/sysctl.d/`.

```bash
sudo sysctl -w net.core.rmem_max=2147483647        # Cyclone DDS; also set SocketReceiveBufferSize min="10MB" in its XML
sudo sysctl -w net.ipv4.ipfrag_time=3
sudo sysctl -w net.ipv4.ipfrag_high_thresh=134217728
```

**Fast DDS on one computer** uses shared memory of 549 kB by default, less than one large cloud. On Humble we measured about 76 % loss at 6 MB and 20 Hz, and 0 % with a 64 MB segment. The profile is in the `slow-sensor` skill: `assets/fastdds_large_messages.xml`.

One lost UDP fragment loses the whole message, which is why clouds disappear on Wi-Fi while small topics look fine. Over Wi-Fi, send compressed or downsampled data, or process on the robot. Inside one host, use composition with intra-process communication or shared memory before tuning the network.

## Several hosts

1. `ping` both ways, the same `ROS_DOMAIN_ID`, the same RMW and preferably the same distro.
2. Multicast: `ros2 multicast receive` on one, `ros2 multicast send` on the other. Many Wi-Fi networks block it. Then list peers explicitly in Cyclone DDS, or use a discovery server (Fast DDS) or a Zenoh router.
3. Wrong interface: with Ethernet, Wi-Fi and Docker present, DDS may choose the wrong one. Name it in the RMW configuration.
4. `ROS_LOCALHOST_ONLY=1` blocks other hosts. From Iron on, see `ROS_AUTOMATIC_DISCOVERY_RANGE`.
5. After changing any of this: `ros2 daemon stop`, then try again. The daemon caches the old graph.
6. Docker: `--network host` for discovery, plus `--ipc host` if shared memory is used.

Then check the clocks (`time-sync.md`). Hosts that see each other but disagree on time are harder to debug than no connection.

## Load on embedded computers

- Look per core (`htop`, `tegrastats` on Jetson). An average of 30 % can hide one full core, and that core sets the rate.
- Set the Jetson power mode (`nvpmodel -q`, `jetson_clocks`) before any benchmark, and log temperature: throttling after ten minutes makes short benchmarks wrong.
- Report p50 and p99 latency from sensor stamp to output stamp, not only frames per second. Measure with the full robot stack running, because recording a bag at the same time changes the result.
- Build with `--cmake-args -DCMAKE_BUILD_TYPE=Release`. Point cloud code without optimisation is often many times slower, and colcon does not set this by default.

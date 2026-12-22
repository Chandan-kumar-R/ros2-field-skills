# Large messages and middleware

Contents: what we measured, Fast DDS, Cyclone DDS, between computers, choosing.

## What we measured

One publisher and one probe on the same computer, best effort, ROS 2 Humble, 2 CPU cores, December 2026. Share of frames lost:

| Message | Fast DDS, default | Fast DDS, 64 MB shared memory | Cyclone DDS, default |
|---|---|---|---|
| 0.3 MB at 20 Hz | 0 % | | |
| 1 MB at 20 Hz | 77 % | | |
| 6 MB at 20 Hz | 76 to 83 % (3 runs) | 0 % (3 runs) | 6 to 10 % (3 runs) |
| 12 MB at 30 Hz | 77 % (1 run) | 0 % (1 run) | 10 % (1 run) |

So the middleware mattered, but one setting mattered more than the choice. These numbers come from one small computer with simple Python nodes. Measure your own. A 64 beam LiDAR cloud is often 3 to 6 MB, and a 1080p colour image is 6 MB, so both are in the range where the default fails.

## Fast DDS (default in most distros)

On one computer it uses shared memory. The default segment is 549 kB, smaller than one large message, so best effort frames are dropped without an error.

```bash
export FASTRTPS_DEFAULT_PROFILES_FILE=/absolute/path/fastdds_large_messages.xml     # Humble
```

- Set it where the **publisher** runs, and restart that node. The subscriber does not need it. Newer releases with Fast DDS 3 use the name `FASTDDS_DEFAULT_PROFILES_FILE`.
- Size: larger than the largest message. In our test 7 MB was enough for one 6 MB topic. The profile uses 64 MB to leave room for several topics and slow subscribers. Each publishing process takes this from `/dev/shm`.
- Docker gives a container 64 MB of `/dev/shm`. Use `--ipc host`, or raise `--shm-size`.
- Check that it is active: while the node runs, `ls -l /dev/shm/fastrtps_*` shows a segment of about 67 MB instead of 549 kB.

## Cyclone DDS

```bash
sudo apt install ros-$ROS_DISTRO-rmw-cyclonedds-cpp
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

It uses UDP also on one computer, so large messages need kernel buffers:

```bash
sudo sysctl -w net.core.rmem_max=2147483647
```

and in the XML that `CYCLONEDDS_URI` points to, inside `<Domain>`: `<Internal><SocketReceiveBufferSize min="10MB"/></Internal>`. Name the network interface too when there are several.

## Between computers

1. Probe on both. Compare the bandwidth in the probe with the link: gigabit Ethernet carries about 115 MB/s, and Wi-Fi often below 20 MB/s with gaps.
2. `Udp RcvbufErrors` in the probe: raise `rmem_max` as above on the **receiving** computer.
3. `Ip ReasmFails`: one lost fragment loses the whole message. Set `net.ipv4.ipfrag_time=3` and `net.ipv4.ipfrag_high_thresh=134217728`, then look for the link that drops packets.
4. Card drops: receive ring size (`ethtool -g`, `ethtool -G`), cable, switch.
5. Not enough bandwidth: no setting helps. Send less: compressed images, a cropped or downsampled cloud, or process on the robot and send results.

Settings from `sysctl -w` are gone after a restart. Put them in `/etc/sysctl.d/`.

## Choosing

- All computers of one robot should use the same middleware. Mixing sometimes works and fails in ways that are hard to see.
- Switch only after tuning the present one, and compare with the same probe, the same message size and the full stack.
- Many subscribers to one large topic on one computer: composition with intra-process communication saves more than any middleware.
- Weak wireless links or many robots: Zenoh (`rmw_zenoh_cpp`) is worth a test. We have not measured it.

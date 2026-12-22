# How the tools decide

Background for people who want to check or change the tools. You do not need it to use the skills.

- [Comparing with ground truth](#comparing-with-ground-truth-why-the-tool-fits-two-things-at-once)
- [Slow sensor](#slow-sensor-how-the-probe-tells-never-made-from-lost)
- [Where the numbers come from](#where-the-numbers-come-from)

## Comparing with ground truth: why the tool fits two things at once

**When you need this:** you measure how accurate your odometry or SLAM is, against a reference with its own clock. That is motion capture, RTK GNSS, a surveying instrument, or a second robot. If you never do that, skip it.

**The problem in one sentence:** the reference tracks a marker or antenna, not the centre of your robot, and its clock differs from yours, and these two errors look the same.

A marker or antenna is rarely at the origin of the robot. If it sits a distance $l$ behind the body and the robot drives at speed $v$, then a position fit cannot tell that apart from a delay:

$$\Delta t_{\text{false}} \approx \frac{l}{v}$$

In a simulated run with a true offset of 2.00 s and a marker 0.25 m behind the centre, minimising position error gave **2.23 s**, with an ATE that looked fine. This is a trap for anyone who tries offsets until ATE is lowest.

`traj_align.py` avoids it in three steps:

1. **Coarse:** correlate the two *speed* profiles. Speed is unaffected by the choice of coordinate frame, and a lever arm does not shift it in time.
2. **Compare:** fit the offset on position as well. If the two disagree by more than 0.04 s, the script refuses to call the result clean.
3. **Joint:** with `--fit-lever`, solve rotation, translation, lever arm and offset together by Gauss-Newton:

$$\min_{R,\,t,\,l,\,\Delta t} \sum_k \left\lVert R\left(p(t_k - \Delta t) + R_b(t_k - \Delta t)\, l\right) + t - p^{\text{ref}}_k \right\rVert^2$$

On the same run a measured lever arm gives 1.989 s and a fitted one 1.983 s. The rest comes from the simulated odometry drift. The script also fits both halves of the run separately, because two clocks that drift apart cannot be corrected with one number, and it says which lever arm axes the motion cannot reveal. For a ground robot that is usually z.

## Slow sensor: how the probe tells "never made" from "lost"

**When you need this:** any sensor topic is slower than promised, and you want to know why `rate_probe.py` says what it says.

Both look like "5 Hz instead of 10". The difference is in the header stamps. If frames were made and then dropped, the smallest gaps between stamps still show the full rate:

```text
SLOW SOURCE   |----|----|----|----|         all gaps are long
LOST          |--|--|-----|--|-----|        short gaps show the real rate, long ones are the holes
BACKLOG       |--|--|--|--|--|--|--|        stamps are perfect, but the messages arrive later and later
```

The probe takes the 10th percentile of the gaps as the true period, so it still works when half of the frames are gone. Meanwhile it reads CPU use for each thread, UDP buffer errors and network card drops from `/proc` and `/sys`. Limit: if a driver stamps at publish time, a slow sensor and a slow driver look the same.

## Where the numbers come from

Checked on ROS 2 Humble or read from package source in December 2026. Forks and later versions may differ.

| Finding | Evidence |
|---|---|
| A reliable subscriber gets nothing from a best-effort publisher | 0 messages against 401 for a best-effort subscriber in the same 4 s. The only trace is one "incompatible QoS" warning |
| A driver and an odometry package can disagree on QoS for one input only | Read from source: one popular package subscribes to the cloud as best effort and to the IMU as reliable. With a best-effort driver, clouds arrive and the IMU does not |
| Some odometry nodes stamp their output with `now()` instead of sensor time | Read from source in one package. We built a small node that does the same: in a replay without sim time its stamps were 12.5 s away from the sensor stamps |
| `ros2 bag play --clock` at its default 40 Hz ruins stamps made with `now()` | 223 different stamps in 555 messages. With `--clock 1000`: 840 in 841 |
| Default Fast DDS loses most large messages, even on one computer | 6 MB at 20 Hz, best effort: 76 to 83 % lost in 3 runs. Also 77 % at 1 MB. Its shared memory segment is 549 kB |
| One setting fixed that better than another middleware | Same test, 3 runs each: 0 % lost with a 64 MB segment, 6 to 10 % with default Cyclone DDS |
| `ros2 topic hz` was not too slow for large messages | It reported 60 Hz for 6 MB messages at 60 Hz. We expected the opposite, and had to correct our own text |
| RPE with `trans_part` is wrong if ground truth has no orientation | 11.5 m, where `point_distance` gave the correct 0.02 m on the same simulated run |

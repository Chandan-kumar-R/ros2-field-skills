#!/usr/bin/env python3
"""Check a ROS bag for the timing and sensor faults that break odometry, fusion and navigation.

Works on ROS 2 bags (sqlite3, mcap) and ROS 1 bags. No ROS installation needed. Use a virtual environment,
because a newer numpy in the system Python can break cv_bridge and other ROS packages:
    python3 -m venv ~/.venvs/rosdebug && ~/.venvs/rosdebug/bin/pip install rosbags numpy
    python3 bag_doctor.py path/to/bag [--distro humble] [--static 3.0] [--json out.json]

To check a live robot, record about 30 s (standing still for the first 5 s) and run this on it.
Exit code: 0 = no FAIL findings, 1 = at least one FAIL, 2 = could not run. The bag is only read.
"""
import argparse
import json
import struct
import sys
from collections import defaultdict
from pathlib import Path

try:
    import numpy as np
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore
except ImportError as e:
    print(f"Cannot import {e.name or 'numpy'}. Install with: pip install rosbags numpy\n"
          "If they are installed, a sourced ROS environment may be shadowing them: run with 'env -u PYTHONPATH'.")
    sys.exit(2)

IMU = "sensor_msgs/msg/Imu"
CLOUD = "sensor_msgs/msg/PointCloud2"
LIVOX = {"livox_ros_driver2/msg/CustomMsg", "livox_ros_driver/msg/CustomMsg"}
TF = "tf2_msgs/msg/TFMessage"
SENSORS = {IMU, CLOUD, "sensor_msgs/msg/NavSatFix", "sensor_msgs/msg/Image",
           "sensor_msgs/msg/CompressedImage", "sensor_msgs/msg/LaserScan",
           "nav_msgs/msg/Odometry", "geometry_msgs/msg/PoseStamped", "geometry_msgs/msg/PointStamped",
           "geometry_msgs/msg/PoseWithCovarianceStamped", "geometry_msgs/msg/TransformStamped"} | LIVOX
# Published at a fixed rate, so a gap means loss. Pose topics can be event driven (AMCL, external trackers).
PERIODIC = {IMU, CLOUD, "sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage", "sensor_msgs/msg/LaserScan"} | LIVOX
TIME_FIELDS = ("t", "time", "timestamp", "timestamps", "time_stamp", "stamps", "offset_time")
PF_DTYPE = {1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8"}

findings = []


def add(level, topic, text, why=""):
    findings.append({"level": level, "topic": topic, "finding": text, "why": why})


def starts_with_header(store, msgtype):
    """True/False from the message definition, None if the type is unknown."""
    fields = getattr(store, "fielddefs", {}).get(msgtype)
    if fields is None:
        return None
    try:
        name, desc = fields[1][0]
        return name == "header" and "std_msgs/msg/Header" in str(desc)
    except (IndexError, TypeError, ValueError):
        return False


def read_stamp(raw):
    # CDR: 4 byte encapsulation then sec, nanosec. ROS 1: 4 byte seq then sec, nsec. Same offset.
    if len(raw) < 12:
        return None
    sec, nsec = struct.unpack_from("<iI", raw, 4)
    return sec + nsec * 1e-9 if nsec < 1_000_000_000 else None


def cloud_times(msg):
    """(field name, dtype, values as float64) of the per-point time field, or None."""
    for f in msg.fields:
        if f.name in TIME_FIELDS and f.datatype in PF_DTYPE:
            n = int(msg.width) * int(msg.height)
            if n == 0:
                return f.name, PF_DTYPE[f.datatype], np.empty(0)
            endian = ">" if msg.is_bigendian else "<"
            dt = np.dtype({"names": ["v"], "formats": [endian + PF_DTYPE[f.datatype]],
                           "offsets": [f.offset], "itemsize": msg.point_step})
            data = np.asarray(msg.data, dtype=np.uint8)
            if msg.row_step and msg.row_step != msg.width * msg.point_step:  # padded rows
                data = data.reshape(msg.height, msg.row_step)[:, : msg.width * msg.point_step].ravel()
            return f.name, PF_DTYPE[f.datatype], np.frombuffer(data.tobytes(), dt, count=n)["v"].astype(float)
    return None


def check_stamps(topic, mtype, hdr, rec):
    """Rates, gaps, ordering, and header clock against the recorder clock."""
    row = {"topic": topic, "type": mtype, "count": len(rec)}
    t = hdr if hdr is not None else rec
    row["stamped"] = hdr is not None
    if len(t) < 3:
        return row
    d = np.diff(t)
    pos = d[d > 0]
    med = float(np.median(pos)) if len(pos) else 0.0
    row["rate_hz"] = 1.0 / med if med else 0.0
    row["max_gap_s"] = float(d.max())
    if hdr is None or mtype not in SENSORS:
        return row
    if np.all(hdr == 0):
        add("FAIL", topic, "header.stamp is always zero", "Nothing downstream can synchronise or transform this data.")
        return row
    back, dup = int((d < 0).sum()), int((d == 0).sum())
    if back:
        add("FAIL", topic, f"stamps go backwards {back} times (worst {d.min():.4f} s)",
            "Most estimators clear their buffers or reset. Look for a clock step, a looped bag, or two publishers.")
    if dup:
        add("WARN", topic, f"{dup} duplicate stamps", "Zero dt between samples breaks integration and interpolation.")
    fwd = d[np.r_[True, d[:-1] >= 0] & (d > 0)]  # ignore the jump forward again after a backwards stamp
    lost = int(np.sum(np.round(fwd[fwd > 1.5 * med] / med) - 1)) if med and mtype in PERIODIC else 0
    if lost:
        share = 100.0 * lost / (len(t) + lost)
        add("FAIL" if share > 5 else "WARN", topic,
            f"about {lost} messages missing ({share:.1f} %), longest gap {d.max():.3f} s at t+{t[int(d.argmax())] - t[0]:.1f} s",
            "Dropped by the driver, the network (QoS) or the recorder. Compare with the live rate on the sensor host.")
    lat = rec - hdr
    m = float(np.median(lat))
    row["record_minus_header_s"] = m
    row["latency_jitter_ms"] = float((np.percentile(lat, 95) - np.percentile(lat, 5)) * 1e3)
    span = hdr[-1] - hdr[0]
    if span > 20 and back == 0 and abs(m) < 3e7:
        # The lower envelope of latency follows the clocks; the rest is queueing delay.
        k = min(20, len(lat) // 5)
        if k >= 4:
            chunks = np.array_split(np.arange(len(lat)), k)
            x = np.array([hdr[c].mean() for c in chunks])
            y = np.array([lat[c].min() for c in chunks])
            slope = float(np.polyfit(x - x[0], y, 1)[0])
            row["drift_ppm"] = slope * 1e6
            if abs(slope) > 2e-4:
                add("WARN", topic, f"header clock drifts {slope * 1e6:.0f} ppm against the recorder "
                    f"({abs(slope) * span * 1e3:.0f} ms over this bag)",
                    "Two free-running clocks, or processing that falls behind real time. A single fixed offset will not fix it.")
    return row


def domain(lat):
    """Name the clock domain of a stream from the median of recorder time minus header time."""
    if abs(lat) > 3e7:
        return "a non-epoch clock (sensor uptime or simulated time)"
    if abs(lat + 37) < 1.0:
        return "TAI (37 s ahead of UTC, usual for a PTP grandmaster)"
    if abs(lat - 37) < 1.0:
        return "a clock 37 s behind UTC (TAI correction applied to a source that already sends UTC)"
    if abs(lat + 18) < 1.0:
        return "GPS time (18 s ahead of UTC)"
    return "epoch"


def check_domains(rows):
    base = [r for r in rows if "record_minus_header_s" in r and r["type"] in SENSORS]
    if base and all(abs(r["record_minus_header_s"]) > 3e7 for r in base):
        add("INFO", "all stamped topics", "header stamps are not epoch time",
            "Normal for a simulation or a re-recorded replay with sim time. On real hardware it means the drivers stamp with uptime.")
        for r in base:
            r["clock"] = "non-epoch"
        return
    for r in base:
        lat = r["record_minus_header_s"]
        r["clock"] = domain(lat)
        if r["clock"] != "epoch":
            add("FAIL", r["topic"], f"stamps are in {r['clock']}; recorder minus header = {lat:.3f} s",
                "Cannot be fused with streams stamped by the host clock. Fix it in the driver or the PTP setup.")
        elif lat < -0.005:
            add("WARN", r["topic"], f"stamps are {-lat * 1e3:.1f} ms in the future of the recorder clock",
                "A message cannot arrive before it was measured, so two clocks disagree (or the bag was re-recorded).")
        elif lat > 1.0:
            add("WARN", r["topic"], f"stamps are {lat:.3f} s older than the recording time",
                "Clock offset between machines, heavy buffering, or a replayed bag that was recorded again.")
    lid = [r for r in base if r["type"] == CLOUD or r["type"] in LIVOX]
    for li in lid:
        for im in (r for r in base if r["type"] == IMU):
            diff = li["record_minus_header_s"] - im["record_minus_header_s"]
            period = 1.0 / li["rate_hz"] if li.get("rate_hz") else 0.1
            # A start-stamped scan legitimately arrives one period (plus transport) after its stamp.
            if diff < -0.02 or diff > period + 0.1:
                add("FAIL" if abs(diff) > 0.5 else "WARN", f"{li['topic']} / {im['topic']}",
                    f"LiDAR and IMU arrival delays differ by {diff:.3f} s (0 to {period + 0.1:.2f} s is plausible)",
                    "Probable clock offset between the two sensors, the most damaging fault for LiDAR-inertial odometry.")
            else:
                add("INFO", f"{li['topic']} / {im['topic']}", "no large LiDAR-IMU clock offset",
                    "Arrival delay cannot reveal offsets shorter than about one scan. If fast rotation still smears the map, "
                    "estimate the offset from motion (for example LI-Init).")


def check_cloud(topic, samples, period):
    info = None
    npts = []
    for stamp, msg in samples:
        npts.append(int(msg.width) * int(msg.height))
        got = cloud_times(msg)
        if got is None:
            add("FAIL", topic, "no per-point time field (fields: " + ", ".join(f.name for f in msg.fields) + ")",
                "The scan cannot be deskewed, so LIO smears whenever the robot moves. Change the driver point type.")
            return None
        name, dt, v = got
        v = v[np.isfinite(v)]
        if len(v) < 10:
            continue
        lo, hi = float(v.min()), float(v.max())
        if hi == lo:
            add("FAIL", topic, f"per-point field '{name}' is constant ({lo:g})", "Filled with a dummy value; deskewing does nothing.")
            return None
        # Pick the unit whose span is closest to one scan period.
        units = {"s": 1.0, "ms": 1e-3, "us": 1e-6, "ns": 1e-9}
        unit = min(units, key=lambda u: abs(np.log((hi - lo) * units[u] / period)))
        s = units[unit]
        span = (hi - lo) * s
        if abs(lo * s) < period and abs(hi * s) < 2 * period:
            ref = "relative to header, " + ("header = scan start" if abs(lo * s) < 0.2 * period else
                                            "header = scan end" if abs(hi * s) < 0.2 * period else "header inside scan")
        else:
            off = lo * s - stamp
            ref = f"absolute, first point {off:+.4f} s from header"
            if abs(off) > 2 * period:
                add("FAIL", topic, f"absolute point times are {off:+.3f} s away from the header stamp",
                    "Header and points use different clocks (header often set to receive time).")
        info = {"field": name, "dtype": dt, "unit": unit, "span_s": round(span, 5), "reference": ref}
        if not 0.5 * period < span < 1.5 * period:
            add("WARN", topic, f"point times span {span * 1e3:.2f} ms but scans are {period * 1e3:.0f} ms apart",
                "Wrong unit, partial scans, or a scan-merging node. Check the time unit setting of the odometry node.")
    if npts and min(npts) < 0.5 * np.median(npts):
        add("WARN", topic, f"point count varies a lot ({min(npts)} to {max(npts)})", "Partial scans or lost packets.")
    if info:
        add("INFO", topic, f"per-point time: '{info['field']}' ({info['dtype']}), unit {info['unit']}, "
            f"span {info['span_s'] * 1e3:.1f} ms, {info['reference']}", "Match this to the odometry node's sensor type and time unit.")
    return info


def check_imu(topic, t, acc, gyr, ori_cov0, static_s, rate):
    if rate < 90:
        add("WARN", topic, f"IMU rate is {rate:.0f} Hz", "LiDAR-inertial odometry usually expects 100 Hz or more, preferably 200+.")
    first = t - t[0] <= static_s
    if first.sum() < 10:
        return
    a, g = acc[first], gyr[first]
    mean, norm = a.mean(0), float(np.linalg.norm(a.mean(0)))
    if 0.9 < norm < 1.1:
        add("FAIL", topic, f"|accel| is {norm:.3f}: units are g, not m/s^2",
            "ROS (REP 103) uses m/s^2. Some nodes rescale this, many do not.")
    moving = float(a.std(0).max()) > 0.03 * max(norm, 1e-6) * 3 or float(np.linalg.norm(g.std(0))) > 0.05
    axis = "xyz"[int(np.abs(mean).argmax())]
    sign = "+" if mean[int(np.abs(mean).argmax())] > 0 else "-"
    if moving:
        add("WARN", topic, f"robot was not still during the first {static_s:g} s (gyro std {np.linalg.norm(g.std(0)):.3f} rad/s)",
            "Most LIO systems estimate gravity and gyro bias at start-up. Restart the bag at a still moment.")
        return
    bias = g.mean(0)
    add("INFO", topic, f"at rest: |accel| {norm:.3f}, gravity on {sign}{axis}, gyro bias [{bias[0]:.4f} {bias[1]:.4f} {bias[2]:.4f}] rad/s",
        "At rest a REP 145 IMU with z up reads +9.81 on z. Any other axis must be covered by the IMU extrinsic.")
    if not 0.9 < norm < 1.1 and not 9.5 < norm < 10.1:
        add("FAIL", topic, f"|accel| at rest is {norm:.2f} m/s^2, expected about 9.81", "Gravity removed, wrong scale, or a bad accelerometer.")
    if float(np.linalg.norm(bias)) > 0.05:
        add("WARN", topic, f"large gyro bias at rest ({np.linalg.norm(bias):.3f} rad/s)", "Could also be deg/s published as rad/s.")
    if ori_cov0 == -1:
        add("INFO", topic, "no orientation in this IMU (covariance[0] = -1)", "Rules out systems that need a 9-axis IMU, such as LIO-SAM.")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("bag", type=Path)
    p.add_argument("--distro", default="humble", help="message definitions for bags that do not carry them (default humble)")
    p.add_argument("--static", type=float, default=3.0, help="seconds at the start expected to be motionless")
    p.add_argument("--clouds", type=int, default=5, help="point clouds to decode per topic")
    p.add_argument("--expect", action="append", default=[], metavar="TOPIC[:HZ]",
                   help="fail if TOPIC is missing or slower than HZ; repeat for more. Turns a bag into a pass/fail test")
    p.add_argument("--json", type=Path, help="also write the result as JSON")
    a = p.parse_args()
    expected = {}
    for e in a.expect:
        topic, _, hz = e.partition(":")
        try:
            expected[topic] = float(hz) if hz else 0.0
        except ValueError:
            p.error(f"--expect {e}: write it as /topic or /topic:10")
    if not a.bag.exists():
        print(f"No such bag: {a.bag}")
        return 2
    try:
        store = get_typestore(Stores[f"ROS2_{a.distro.upper()}"])
    except KeyError:
        print("Unknown --distro. Known: " + ", ".join(s.name[5:].lower() for s in Stores if s.name.startswith("ROS2_")))
        return 2

    rec, hdr, imu, clouds, types, qos = (defaultdict(list) for _ in range(6))
    skipped = defaultdict(int)
    try:
        reader = AnyReader([a.bag], default_typestore=store)
        reader.open()
    except Exception as e:  # rosbags raises several types for unreadable bags
        print(f"Cannot open bag: {e}\nIf metadata.yaml is missing or the recorder crashed, run: ros2 bag reindex <bag>")
        return 2
    try:
        ts = reader.typestore
        known = {c.id: starts_with_header(ts, c.msgtype) for c in reader.connections}
        totals = defaultdict(int)
        for c in reader.connections:
            totals[c.topic] += c.msgcount
            types[c.topic] = c.msgtype
            for q in getattr(c.ext, "offered_qos_profiles", None) or []:
                qos[c.topic].append(getattr(getattr(q, "reliability", None), "name", "?").lower())
        seen = defaultdict(int)
        for c, tns, raw in reader.messages():
            t = tns * 1e-9
            i = seen[c.topic]
            seen[c.topic] += 1
            rec[c.topic].append(t)
            if known[c.id] is not False:
                s = read_stamp(raw)
                if known[c.id] is None and (s is None or abs(s - t) > 86400):
                    s = None  # unknown type that does not look like it starts with a header
                if s is not None:
                    hdr[c.topic].append(s)
            try:
                if c.msgtype == IMU:
                    m = reader.deserialize(raw, c.msgtype)
                    w, f = m.angular_velocity, m.linear_acceleration
                    imu[c.topic].append((f.x, f.y, f.z, w.x, w.y, w.z, float(m.orientation_covariance[0])))
                elif c.msgtype == CLOUD and i % max(1, totals[c.topic] // max(1, a.clouds)) == 0 and len(clouds[c.topic]) < a.clouds:
                    clouds[c.topic].append((hdr[c.topic][-1], reader.deserialize(raw, c.msgtype)))
            except Exception as e:
                skipped[f"{c.topic}: {type(e).__name__}"] += 1
    finally:
        reader.close()

    if not rec:
        print("The bag holds no messages.")
        for topic in expected:
            print(f"[FAIL] {topic}: expected but has no messages\n       The node may have crashed at start. Read its log.")
        return 1 if expected else 2
    rows = []
    for topic in sorted(rec):
        h = np.array(hdr[topic]) if len(hdr[topic]) == len(rec[topic]) else None
        rows.append(check_stamps(topic, types[topic], h, np.array(rec[topic])))
    check_domains(rows)
    by = {r["topic"]: r for r in rows}
    cloud_info = {}
    for topic, s in clouds.items():
        rate = by[topic].get("rate_hz") or 10.0
        cloud_info[topic] = check_cloud(topic, s, 1.0 / rate)
    for topic, v in imu.items():
        if len(hdr[topic]) == len(v) and len(v) > 20:
            v = np.array(v)
            check_imu(topic, np.array(hdr[topic]), v[:, :3], v[:, 3:6], v[0, 6], a.static, by[topic].get("rate_hz", 0))
    duration = max(max(v) for v in rec.values()) - min(min(v) for v in rec.values())
    for topic, hz in expected.items():
        if topic not in rec:
            add("FAIL", topic, "expected but has no messages", "Not published, not recorded, or the recorder's QoS did not match.")
        elif duration and len(rec[topic]) / duration < 0.9 * hz:
            add("FAIL", topic, f"{len(rec[topic]) / duration:.1f} Hz averaged over the bag, expected {hz:g} Hz",
                "Started late, stopped early, or cannot keep up. Compare the rate in the table with this average.")
    for key, n in skipped.items():
        add("WARN", key.split(":")[0], f"{n} messages could not be decoded ({key.split(': ')[1]})", "Try another --distro.")
    if "/tf_static" not in types:
        add("WARN", "/tf_static", "not recorded", "Extrinsics must come from the URDF or config when this bag is replayed.")
    if "/clock" in types:
        add("WARN", "/clock", "recorded in the bag", "With 'ros2 bag play --clock' two publishers fight over /clock. Exclude one.")

    print(f"Bag: {a.bag}   duration {duration:.1f} s\n")
    print(f"{'topic':<38}{'msgs':>8}{'Hz':>8}{'max gap s':>11}{'delay ms':>11}{'jitter ms':>11}  qos")

    def delay(r):
        v = r.get("record_minus_header_s")
        return " " * 10 + "-" if v is None else f"{'non-epoch':>11}" if abs(v) > 3e7 else f"{v * 1e3:>11.1f}"

    for r in rows:
        f = lambda k, w, s=1.0, d=1: f"{r[k] * s:>{w}.{d}f}" if k in r else " " * (w - 1) + "-"
        print(f"{r['topic'][:37]:<38}{r['count']:>8}{f('rate_hz', 8)}{f('max_gap_s', 11, 1, 3)}"
              f"{delay(r)}{f('latency_jitter_ms', 11)}  {'/'.join(sorted(set(qos[r['topic']]))) or '-'}")
    print("\ndelay = recorder time minus header.stamp (median)\n")
    order = {"FAIL": 0, "WARN": 1, "INFO": 2}
    findings.sort(key=lambda f: order[f["level"]])
    for f in findings:
        print(f"[{f['level']}] {f['topic']}: {f['finding']}\n       {f['why']}")
    fails = sum(f["level"] == "FAIL" for f in findings)
    print(f"\n{fails} FAIL, {sum(f['level'] == 'WARN' for f in findings)} WARN")
    if a.json:
        a.json.write_text(json.dumps({"bag": str(a.bag), "topics": rows, "clouds": cloud_info, "findings": findings}, indent=2))
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())

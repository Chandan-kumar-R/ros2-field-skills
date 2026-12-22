#!/usr/bin/env python3
"""Find out where the messages of a slow sensor topic go missing.

    python3 rate_probe.py /points --expect 10
Run it first on the computer where the driver runs, then on the computer that uses the data, and compare.

'ros2 topic hz' gives the rate. This also gives the reason: from the header stamps it
separates three cases that look the same from outside:
  SLOW SOURCE   stamps are far apart: the frames were never made (sensor mode, exposure, cable, driver code, CPU)
  LOST          stamps show the full rate but some are absent: the frames were made and then dropped (driver queue, DDS, network)
  BACKLOG       every frame arrives, but later and later: something cannot keep up
Meanwhile it watches CPU per thread, UDP buffer errors and network drops. Needs a sourced ROS 2 environment. Only listens and reads.
Exit code: 0 = expected rate, 1 = too slow, 2 = could not decide.
"""
import argparse
import glob
import json
import os
import struct
import sys
import time
from pathlib import Path

TICK = os.sysconf("SC_CLK_TCK")


def read(path):
    try:
        return Path(path).read_text().strip()
    except (OSError, UnicodeDecodeError):
        return ""


def threads():
    """CPU ticks per thread, with the process it belongs to."""
    out = {}
    for path in glob.glob("/proc/[0-9]*/task/[0-9]*/stat"):
        text = read(path)
        if ")" not in text:
            continue
        name, rest = text[text.index("(") + 1:text.rindex(")")], text[text.rindex(")") + 2:].split()
        pid, tid = path.split("/")[2], path.split("/")[4]
        out[pid, tid] = (name, int(rest[11]) + int(rest[12]))
    return out


def counters():
    out = {}
    lines = read("/proc/net/snmp").splitlines()
    for head, val in zip(lines[::2], lines[1::2]):
        proto = head.split(":")[0]
        out.update({f"{proto} {k}": int(v) for k, v in zip(head.split()[1:], val.split()[1:])})
    for net in glob.glob("/sys/class/net/*"):
        for k in ("rx_dropped", "rx_missed_errors", "rx_errors", "tx_dropped"):
            out[f"{Path(net).name} {k}"] = int(read(f"{net}/statistics/{k}") or 0)
    return out


def process_name(pid):
    args = [x for x in read(f"/proc/{pid}/cmdline").split("\0") if x]
    script = next((x for x in args[1:3] if x.endswith(".py")), None) if args and "python" in args[0] else None
    return Path(script or (args[0] if args else "?")).name


def listen(topic, seconds):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rosidl_runtime_py.utilities import get_message
    rclpy.init()
    node = rclpy.create_node("rate_probe", enable_rosout=False, start_parameter_services=False)
    try:
        end = time.monotonic() + 5
        while time.monotonic() < end and not node.get_publishers_info_by_topic(topic):
            rclpy.spin_once(node, timeout_sec=0.1)
        pubs = node.get_publishers_info_by_topic(topic)
        if not pubs:
            return None, [], {}
        cls = get_message(pubs[0].topic_type)
        stamped = next(iter(cls.get_fields_and_field_types().values()), "") == "std_msgs/Header"
        log = []

        def on_message(raw):
            now = time.time()
            stamp = None
            if stamped and len(raw) >= 12:
                sec, nsec = struct.unpack_from("<iI", raw, 4)
                stamp = sec + nsec * 1e-9 if sec else None
            log.append((now, stamp, len(raw)))

        node.create_subscription(cls, topic, on_message, QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT), raw=True)
        warm = time.monotonic() + 1.0
        while time.monotonic() < warm:
            rclpy.spin_once(node, timeout_sec=0.1)
        log.clear()
        before = threads(), counters(), time.process_time(), time.monotonic()
        while time.monotonic() - before[3] < seconds:
            rclpy.spin_once(node, timeout_sec=0.1)
        wall = time.monotonic() - before[3]
        own = (time.process_time() - before[2]) / wall
        after_t, after_c = threads(), counters()
        pubs = node.get_publishers_info_by_topic(topic) or pubs  # node names arrive later than topics
        busy = []
        for key, (name, ticks) in after_t.items():
            used = (ticks - before[0].get(key, (name, ticks))[1]) / TICK / wall
            if used > 0.5 and int(key[0]) != os.getpid():
                busy.append((round(used, 2), process_name(key[0]), name))
        delta = {k: v - before[1].get(k, v) for k, v in after_c.items() if v > before[1].get(k, v)}
        name = "an unknown node" if "UNKNOWN" in pubs[0].node_name else f"{pubs[0].node_namespace.rstrip('/')}/{pubs[0].node_name}"
        info = {"type": pubs[0].topic_type, "publisher": name,
                "publishers": len(pubs), "reliability": pubs[0].qos_profile.reliability.name.lower(),
                "subscribers": max(0, node.count_subscribers(topic) - 1), "wall_s": round(wall, 2), "own_cpu": round(own, 2),
                "busy_threads": sorted(busy, reverse=True)[:5], "counters": delta}
        return info, log, delta
    finally:
        node.destroy_node()
        rclpy.shutdown()


def quantile(values, q):
    values = sorted(values)
    return values[min(len(values) - 1, int(q * len(values)))]


def judge(info, log, expect):
    """Return (verdict, exit code, reasons, numbers)."""
    wall = info["wall_s"]
    r = {"rate_hz": round(len(log) / wall, 2)}
    if len(log) < 5:
        return "TOO FEW", 2, ["fewer than 5 messages arrived; raise --seconds, or check for an 'incompatible QoS' warning"], r
    size = sum(x[2] for x in log) / len(log)
    r.update(message_mb=round(size / 1e6, 3), bandwidth_mb_s=round(size * len(log) / wall / 1e6, 1))
    stamps = [s for _, s, _ in log if s is not None]
    why = []
    source = None
    if len(stamps) == len(log):
        gaps = [b - a for a, b in zip(stamps, stamps[1:]) if b > a]
        if len(gaps) >= 4:
            short = quantile(gaps, 0.10)  # the spacing when nothing is lost, even with heavy loss
            source = 1 / short
            r["stamp_rate_hz"] = round(source, 2)
            r["absent"] = round(sum(max(0, round(g / short) - 1) for g in gaps) / (len(gaps) + sum(max(0, round(g / short) - 1) for g in gaps)), 3)
        age = [t - s for t, s, _ in log]
        k = max(2, len(age) // 4)
        first, last = quantile(age[:k], 0.5), quantile(age[-k:], 0.5)
        r["delay_ms"] = round(quantile(age, 0.5) * 1e3, 1)
        if last - first > max(0.05, 0.03 * wall):
            r["delay_growth_ms_per_s"] = round((last - first) / wall * 1e3, 1)
    if r["rate_hz"] >= 0.9 * expect:
        why.append("the expected rate arrives on this computer; if a node still sees less, look at that node, or probe on its computer")
        if r.get("absent", 0) > 0.02:
            why.append(f"but {r['absent']:.0%} of the frames are already lost on the way, so there is little margin")
        return "OK HERE", 0, why, r
    if info["own_cpu"] > 0.8:
        return "PROBE TOO SLOW", 2, [f"this probe used {info['own_cpu']:.0%} of a core itself; measure a smaller topic, or record a bag"], r
    hot = [b for b in info["busy_threads"] if b[0] >= 0.85]
    if source is None:
        verdict = "SLOW, CAUSE UNKNOWN"
        why.append("no usable header stamps, so slow source and loss cannot be told apart here; probe on the driver's computer")
    elif source >= 0.85 * expect and r["absent"] < 0.05:
        verdict = "BACKLOG"
        why.append(f"frames are stamped at {source:.1f} Hz and none are absent, but they leave at only {r['rate_hz']:g} Hz: they wait in a queue")
        why.append("the queue is before the publisher or in its writer: find the slow step (decoding, conversion, publish), and keep only the newest frame")
    elif source >= 0.85 * expect:
        verdict = "LOST"
        why.append(f"frames are stamped at {source:.1f} Hz but {r['absent']:.0%} of them are absent: they were made, then dropped")
        c = info["counters"]
        if c.get("Udp RcvbufErrors"):
            why.append(f"UDP receive buffer overflowed {c['Udp RcvbufErrors']} times (rmem_max is {read('/proc/sys/net/core/rmem_max')})")
        if c.get("Ip ReasmFails"):
            why.append(f"{c['Ip ReasmFails']} fragmented packets could not be put together")
        why += [f"network card: {k} +{v}" for k, v in c.items() if k.split(" ")[-1] in ("rx_dropped", "rx_missed_errors", "rx_errors")]
        if len(why) == 1:
            why.append("no kernel or network errors during the test: suspect the driver's own queue or the DDS shared memory and writer queue")
            if r["message_mb"] > 0.5:
                why.append(f"messages are large ({r['message_mb']:.1f} MB): test the DDS buffers first, see references/middleware.md")
    else:
        verdict = "SLOW SOURCE"
        why.append(f"the stamps themselves are spaced for only {source:.1f} Hz: the missing frames were never made, so DDS and network are not the cause")
        ratio = expect / source
        if abs(ratio - round(ratio)) < 0.05 and round(ratio) >= 2:
            why.append(f"exactly 1/{round(ratio)} of the expected rate: often a sensor mode, a frame-skip setting, or exposure longer than the frame time")
        if not hot:
            why.append("no thread is near a full core: the driver is waiting, so look at sensor mode, exposure, cable and USB or network link")
    for used, proc, thread in hot:
        why.append(f"thread '{thread}' of {proc} uses {used:.0%} of one core: a single full thread sets the rate, whatever the average CPU says")
    if "delay_growth_ms_per_s" in r and verdict != "OK HERE":
        why.append(f"delay grows by {r['delay_growth_ms_per_s']} ms every second: something is falling behind and queueing")
    return verdict, 1, why, r


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("topic")
    p.add_argument("--expect", type=float, required=True, help="rate in Hz that the sensor should give in its CURRENT mode")
    p.add_argument("--seconds", type=float, default=10.0)
    p.add_argument("--json", action="store_true")
    a = p.parse_args()
    try:
        info, log, _ = listen(a.topic, a.seconds)
    except ImportError as e:
        print(f"Cannot import {e.name}. Source the ROS 2 environment that holds rclpy and the message package.")
        return 2
    if info is None:
        print(f"Nobody publishes {a.topic}. Check the name, ROS_DOMAIN_ID, and that both sides use the same RMW.")
        return 2
    verdict, code, why, r = judge(info, log, a.expect)
    if a.json:
        print(json.dumps({"topic": a.topic, "expect_hz": a.expect, "verdict": verdict, "reasons": why, **r, **info}, indent=1))
        return code
    print(f"{a.topic}  {info['type']}  from {info['publisher']} ({info['reliability']}), {info['subscribers']} other subscribers")
    print("  " + "   ".join(f"{k} {v}" for k, v in r.items()))
    print(f"\n{verdict}  ({r['rate_hz']:g} of {a.expect:g} Hz)")
    for w in why:
        print(f"  - {w}")
    return code


if __name__ == "__main__":
    sys.exit(main())

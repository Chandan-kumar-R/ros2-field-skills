#!/usr/bin/env python3
"""Save what a healthy robot looks like, and later list what is different.

    python3 robot_snapshot.py save good-monday --ws ~/ws --expect /points:10
    python3 robot_snapshot.py save now --ws ~/ws
    python3 robot_snapshot.py diff good-monday now

'save' needs a sourced ROS 2 environment and only listens and reads. Run it on every computer of the robot, because clocks,
packages and power settings belong to one computer. 'diff' and 'list' work anywhere.
Parameters whose name looks like a password or token are stored as <hidden>.
Exit code: 0 = same (or saved), 1 = different (or not healthy enough to save), 2 = could not run.
"""
import argparse
import glob
import hashlib
import json
import math
import os
import platform
import re
import shutil
import socket
import struct
import subprocess
import sys
import time
from pathlib import Path

SECRET = re.compile(r"passw|secret|token|api_?key|credential|private_?key|psk", re.I)
URL_LOGIN = re.compile(r"://[^/\s:@]+:[^/\s@]+@")
# Parts of names that change on every start
RANDOM = [(re.compile(r"(transform_listener_impl_)[0-9a-f]+"), r"\1*"), (re.compile(r"(static_transform_publisher_)\w{16}$"), r"\1*"), (re.compile(r"_\d{4,}(?=$|/)"), "_*"),
          (re.compile(r"_[0-9a-f]{12,}(?=$|/)"), "_*")]
PACKAGES = re.compile(r"^(ros-|nvidia-|librealsense|ouster|zed|libcuda|linux-image-|chrony|linuxptp)")
SYSCTL = ["net/core/rmem_max", "net/core/rmem_default", "net/core/wmem_max", "net/ipv4/ipfrag_time",
          "net/ipv4/ipfrag_high_thresh", "kernel/shmmax"]
ENV = ["ROS_DISTRO", "RMW_IMPLEMENTATION", "ROS_DOMAIN_ID", "ROS_LOCALHOST_ONLY", "ROS_AUTOMATIC_DISCOVERY_RANGE",
       "ROS_STATIC_PEERS", "ROS_DISCOVERY_SERVER", "CYCLONEDDS_URI", "FASTRTPS_DEFAULT_PROFILES_FILE",
       "FASTDDS_DEFAULT_PROFILES_FILE", "RMW_FASTRTPS_USE_QOS_FROM_XML", "ZENOH_ROUTER_CONFIG_URI"]
# Printed in this order: what most often explains a robot that worked before comes first
ORDER = ["clock", "topics", "static_tf", "parameters", "files", "git", "system", "environment", "packages", "nodes"]


def sh(*cmd, timeout=10):
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        return r.stdout.strip() if r.returncode == 0 else None
    except (OSError, subprocess.TimeoutExpired):
        return None


def read(path):
    try:
        return Path(path).read_text().strip()
    except (OSError, UnicodeDecodeError):
        return None


def digest(data):
    return "sha1 " + hashlib.sha1(data if isinstance(data, bytes) else data.encode()).hexdigest()[:10]


def tidy(name):
    for pattern, new in RANDOM:
        name = pattern.sub(new, name)
    return name


# ---------------------------------------------------------------- this computer

def host_clock():
    out = {}
    csv = sh("chronyc", "-c", "tracking")
    if csv and len(csv.split(",")) >= 14:
        f = csv.split(",")
        out.update({"source": f[1] or f[0], "offset_ms": round(float(f[4]) * 1e3, 4), "status": f[13]})
    elif shutil.which("timedatectl"):
        out["synchronised"] = sh("timedatectl", "show", "-p", "NTPSynchronized", "--value") or "unknown"
    return out


def host_system():
    out = {"kernel": platform.release(), "cpus_online": os.cpu_count()}
    gov = {read(p) for p in glob.glob("/sys/devices/system/cpu/cpu*/cpufreq/scaling_governor")} - {None}
    if gov:
        out["cpu_governor"] = ", ".join(sorted(gov))
    mode = sh("nvpmodel", "-q")
    if mode:
        out["jetson_power_mode"] = " ".join(mode.split())
    for key in SYSCTL:
        v = read("/proc/sys/" + key)
        if v is not None:
            out["sysctl " + key.replace("/", ".")] = v
    for dev in sorted(glob.glob("/sys/bus/usb/devices/*")):
        name, speed = read(dev + "/product"), read(dev + "/speed")
        if name and speed and "Host Controller" not in name:
            key = f"usb {name} {read(dev + '/idVendor')}:{read(dev + '/idProduct')}"
            out[key if key not in out else f"{key} ({Path(dev).name})"] = f"{speed} Mbit/s"
    for net in sorted(glob.glob("/sys/class/net/*")):
        name = Path(net).name
        if name == "lo" or name.startswith(("veth", "br-", "docker")):
            continue
        speed = read(net + "/speed")
        out[f"network {name}"] = f"{read(net + '/operstate')}, mtu {read(net + '/mtu')}" + (
            f", {speed} Mbit/s" if speed and int(speed) > 0 else "")
    return out


def host_environment():
    out = {k: URL_LOGIN.sub("://<hidden>@", os.environ[k]) for k in ENV if os.environ.get(k)}
    for k in ("CYCLONEDDS_URI", "FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE"):
        text = read(out.get(k, "").replace("file://", "")) if out.get(k) else None
        if text:
            out[k + " content"] = digest(text)
    return out


def host_packages():
    listing = sh("dpkg-query", "-W", "-f", "${Package} ${Version}\n", timeout=30) or ""
    return dict(line.split(" ", 1) for line in listing.splitlines() if PACKAGES.match(line) and " " in line)


def workspace_git(roots):
    out = {}
    for root in roots:
        root = Path(root).expanduser().resolve()
        for base, dirs, files in os.walk(root):
            if len(Path(base).relative_to(root).parts) > 5:
                dirs[:] = []
                continue
            if ".git" in dirs or ".git" in files:
                commit = sh("git", "-C", base, "rev-parse", "--short=10", "HEAD") or "no commit"
                branch = sh("git", "-C", base, "rev-parse", "--abbrev-ref", "HEAD") or "?"
                changed = (sh("git", "-C", base, "status", "--porcelain") or "").splitlines()
                diff = sh("git", "-C", base, "diff", "HEAD", timeout=30) or ""
                state = f"{len(changed)} uncommitted, {digest(diff + ''.join(changed))}" if changed else "clean"
                out[str(Path(base).relative_to(root)) if Path(base) != root else root.name] = f"{branch} {commit}, {state}"
            dirs[:] = [d for d in dirs if d not in (".git", "build", "install", "log", "node_modules")]
    return out


def watched_files(patterns):
    out = {}
    for pattern in patterns:
        hits = [p for p in glob.glob(os.path.expanduser(pattern), recursive=True) if os.path.isfile(p)]
        if not hits:
            print(f"warning: --file {pattern} matches nothing", file=sys.stderr)
        for p in sorted(hits):
            try:
                out[p] = digest(Path(p).read_bytes())
            except OSError as e:
                out[p] = f"unreadable ({e.strerror})"
    return out


# ---------------------------------------------------------------- the ROS graph

def ros_graph(seconds, with_rates):
    import rclpy
    from rcl_interfaces.srv import GetParameters, ListParameters
    from rclpy.parameter import parameter_value_to_python
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rosidl_runtime_py.utilities import get_message
    from tf2_msgs.msg import TFMessage

    rclpy.init()
    me = rclpy.create_node("robot_snapshot", enable_rosout=False, start_parameter_services=False)

    def spin(duration, done=lambda: False):
        end = time.monotonic() + duration
        while time.monotonic() < end and not done():
            rclpy.spin_once(me, timeout_sec=0.05)

    try:
        spin(3.0)  # discovery
        mine = me.get_name()
        nodes = {(ns.rstrip("/") + "/" + n) for n, ns in me.get_node_names_and_namespaces()
                 if n != mine and not n.startswith(("_ros2cli", "_ros2_"))}
        topics, seen = {}, {}
        skip = ("/rosout", "/parameter_events")
        for topic, types in me.get_topic_names_and_types():
            pubs = me.get_publishers_info_by_topic(topic)
            if topic in skip or not pubs:
                continue
            q = pubs[0].qos_profile
            topics[topic] = {"type": types[0], "publishers": len(pubs), "reliability": q.reliability.name.lower(),
                             "durability": q.durability.name.lower()}
            if not with_rates:
                continue
            try:
                cls = get_message(types[0])
            except (ModuleNotFoundError, AttributeError, ValueError):
                topics[topic]["note"] = "message package not sourced here"
                continue
            stamped = next(iter(cls.get_fields_and_field_types().values()), "") == "std_msgs/Header"
            log = seen[topic] = []

            def on_message(raw, log=log, stamped=stamped):
                sec, nsec = struct.unpack_from("<iI", raw, 4) if stamped and len(raw) >= 12 else (0, 0)
                log.append((time.monotonic(), time.time() - sec - nsec * 1e-9 if sec else None))

            me.create_subscription(cls, topic, on_message, QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT), raw=True)

        static = {}

        def on_tf(msg):
            for t in msg.transforms:
                p, q = t.transform.translation, t.transform.rotation
                s = -1.0 if q.w < 0 else 1.0  # q and -q are the same rotation
                static[f"{t.header.frame_id} -> {t.child_frame_id}"] = [round(v, 5) for v in (p.x, p.y, p.z, s * q.x, s * q.y, s * q.z, s * q.w)]

        me.create_subscription(TFMessage, "/tf_static", on_tf, QoSProfile(
            depth=100, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        cpu0, wall0 = time.process_time(), time.monotonic()
        spin(seconds if with_rates else 1.5)
        load = (time.process_time() - cpu0) / (time.monotonic() - wall0)
        if with_rates and load > 0.8:
            print(f"warning: this script used {load:.0%} of a core, so the measured rates may be too low", file=sys.stderr)
        for topic, log in seen.items():
            if len(log) > 2 and log[-1][0] > log[0][0]:
                topics[topic]["rate_hz"] = round((len(log) - 1) / (log[-1][0] - log[0][0]), 2)
            ages = sorted(a for _, a in log if a is not None)
            if ages:
                topics[topic]["age_ms"] = round(ages[len(ages) // 2] * 1e3, 1)

        params = {}
        for name in sorted(nodes):
            lister, getter = me.create_client(ListParameters, name + "/list_parameters"), me.create_client(GetParameters, name + "/get_parameters")
            if not lister.wait_for_service(timeout_sec=1.0):
                continue
            f = lister.call_async(ListParameters.Request())
            spin(3.0, f.done)
            if not f.done():
                params[f"{tidy(name)} (all)"] = "node did not answer"
                continue
            keys = [k for k in f.result().result.names if not k.startswith("qos_overrides.")]
            f = getter.call_async(GetParameters.Request(names=keys))
            spin(3.0, f.done)
            for k, v in zip(keys, f.result().values if f.done() else []):
                v = parameter_value_to_python(v)
                v = list(v) if hasattr(v, "tolist") or isinstance(v, (bytes, tuple)) else v
                if SECRET.search(k):
                    v = "<hidden>"
                elif isinstance(v, str):
                    v = digest(v) if len(v) > 300 else URL_LOGIN.sub("://<hidden>@", v)
                params[f"{tidy(name)} {k}"] = v
            me.destroy_client(lister)
            me.destroy_client(getter)
        return {"nodes": {tidy(n): "running" for n in nodes}, "topics": topics, "static_tf": static, "parameters": params}
    finally:
        me.destroy_node()
        rclpy.shutdown()


# ---------------------------------------------------------------- comparing

def differs(section, key, a, b):
    """Return a reason if the difference matters, else None."""
    if section == "clock" and key == "offset_ms":
        return "clock" if abs(b) > 2.0 and abs(b) > 3 * abs(a) else None
    if key.endswith(" rate_hz"):
        return "rate" if max(a, b) >= 1.0 and abs(a - b) > 0.15 * max(a, b) else None
    if key.endswith(" age_ms"):
        return "delay or clock" if abs(a - b) > max(30.0, 0.5 * abs(a)) else None
    if section == "static_tf" and isinstance(a, list) and isinstance(b, list):
        moved, turned = math.dist(a[:3], b[:3]), 2 * math.degrees(math.acos(min(1.0, abs(sum(x * y for x, y in zip(a[3:], b[3:]))))))
        return f"moved {moved * 1e3:.1f} mm, turned {turned:.2f} deg" if moved > 5e-4 or turned > 0.05 else None
    number = (int, float)
    if isinstance(a, number) and isinstance(b, number) and not isinstance(a, bool) and not isinstance(b, bool):
        return None if math.isclose(a, b, rel_tol=1e-9, abs_tol=1e-12) else "value"
    return None if a == b else "value"


def flatten(section, data):
    if section != "topics":
        return data
    return {f"{t} {k}": v for t, d in data.items() for k, v in d.items()}


def compare(old, new):
    out = []
    for section in ORDER:
        if section not in old or section not in new:
            if (section in old) != (section in new):
                out.append((section, "NOTE", "section", "recorded in only one snapshot", "", ""))
            continue
        a, b = old[section], new[section]
        gone, added = [k for k in a if k not in b], [k for k in b if k not in a]
        # A node or topic that is gone is one line, not one line for each of its details.
        lost_nodes = {n for n in old.get("nodes", {}) if n not in new.get("nodes", {})}
        new_nodes = {n for n in new.get("nodes", {}) if n not in old.get("nodes", {})}
        for k in gone:
            if section != "parameters" or k.split(" ")[0] not in lost_nodes:
                out.append((section, "MISSING", k, "", "", ""))
        fa, fb = flatten(section, a), flatten(section, b)
        for k in fa:
            if section == "topics" and k.rsplit(" ", 1)[0] in gone:
                continue
            if k in fb:
                why = differs(section, k, fa[k], fb[k])
                if why:
                    out.append((section, "CHANGED", k, why, fa[k], fb[k]))
            elif section == "topics" and k.endswith(" rate_hz") and fa[k] >= 1.0:
                out.append((section, "SILENT", k.rsplit(" ", 1)[0], "publisher exists but sent nothing", fa[k], 0))
        for k in added:
            if section != "parameters" or k.split(" ")[0] not in new_nodes:
                out.append((section, "NEW", k, "", "", ""))
    return out


def show(value):
    text = value if isinstance(value, str) else json.dumps(value)
    return text if len(text) <= 60 else text[:57] + "..."


def report(rows, limit):
    section = None
    count = {}
    for s, kind, key, why, a, b in rows:
        count[s] = count.get(s, 0) + 1
        if s != section:
            section = s
            print(f"\n{s}")
        if count[s] > limit:
            continue
        line = f"  {kind:<8} {key}"
        if kind in ("CHANGED", "SILENT"):
            line += f"\n           {show(a)}  ->  {show(b)}" + (f"   ({why})" if why != "value" else "")
        elif why:
            line += f": {why}"
        print(line)
    for s, n in count.items():
        if n > limit:
            print(f"\n{s}: {n - limit} more not shown, use --all")


# ---------------------------------------------------------------- commands

def find(folder, name):
    if Path(name).is_file():
        return Path(name)
    host = socket.gethostname()
    for p in (folder / f"{name}.{host}.json", *sorted(folder.glob(f"{name}.*.json"))):
        if p.is_file():
            return p
    raise FileNotFoundError(f"No snapshot '{name}' in {folder}")


def cmd_save(a):
    try:
        import rclpy  # noqa: F401
    except ImportError:
        print("Cannot import rclpy. Source your ROS 2 environment first.")
        return 2
    data = {"name": a.name, "host": socket.gethostname(), "time": time.strftime("%Y-%m-%dT%H:%M:%S%z"), "format": 1}
    data.update(ros_graph(a.seconds, not a.no_rates))
    data.update({"clock": host_clock(), "system": host_system(), "environment": host_environment(), "packages": host_packages()})
    if a.ws:
        data["git"] = workspace_git(a.ws)
    if a.file:
        data["files"] = watched_files(a.file)
    bad = []
    for e in a.expect:
        topic, _, hz = e.partition(":")
        rate = data["topics"].get(topic, {}).get("rate_hz", 0.0)
        if topic not in data["topics"] or rate < 0.9 * float(hz or 0):
            bad.append(f"{topic}: {rate:g} Hz, expected {hz or 'any'}")
    if bad:
        print("Not saved, because the robot is not healthy:\n  " + "\n  ".join(bad))
        return 1
    if not data["nodes"]:
        print("Not saved: no ROS nodes found. Is the robot running, and do ROS_DOMAIN_ID and the RMW match?")
        return 2
    a.dir.mkdir(parents=True, exist_ok=True)
    path = a.dir / f"{a.name}.{data['host']}.json"
    if path.exists() and not a.force:
        print(f"{path} exists. Use --force to replace it.")
        return 2
    path.write_text(json.dumps(data, indent=1, sort_keys=True))
    path.chmod(0o600)
    print(f"Saved {path}\n{len(data['nodes'])} nodes, {len(data['topics'])} topics, {len(data['parameters'])} parameters, "
          f"{len(data['static_tf'])} static transforms, {len(data.get('git', {}))} git repositories")
    return 0


def cmd_diff(a):
    try:
        old, new = (json.loads(find(a.dir, n).read_text()) for n in (a.good, a.now))
    except (OSError, json.JSONDecodeError) as e:
        print(e)
        return 2
    print(f"good: {old['name']} on {old['host']}, {old['time']}\nnow:  {new['name']} on {new['host']}, {new['time']}")
    if old["host"] != new["host"]:
        print("warning: different computers, so clock, system and package lines compare two machines")
    rows = [r for r in compare(old, new) if not any(re.search(p, f"{r[0]} {r[2]}") for p in a.ignore)]
    if a.json:
        print(json.dumps([dict(zip(("section", "kind", "key", "why", "good", "now"), r)) for r in rows], indent=1))
    elif rows:
        report(rows, 10**9 if a.all else 12)
        print(f"\n{len(rows)} differences")
    else:
        print("\nNo differences that matter.")
    return 1 if rows else 0


def cmd_list(a):
    for p in sorted(a.dir.glob("*.json"), key=lambda p: p.stat().st_mtime):
        d = json.loads(p.read_text())
        print(f"{d['name']:<24} {d['host']:<20} {d['time']}")
    return 0


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--dir", type=Path, default=Path("~/.ros/robot_snapshots").expanduser(), help="where snapshots are kept")
    sub = p.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("save", help="record the running robot")
    s.add_argument("name")
    s.add_argument("--ws", action="append", default=[], help="workspace to scan for git repositories; repeat for more")
    s.add_argument("--file", action="append", default=[], help="file or glob to watch, such as calibration YAML; repeat for more")
    s.add_argument("--expect", action="append", default=[], metavar="TOPIC[:HZ]", help="refuse to save unless this topic runs")
    s.add_argument("--seconds", type=float, default=6.0, help="how long to measure topic rates")
    s.add_argument("--no-rates", action="store_true", help="do not subscribe to topics (for a heavily loaded robot)")
    s.add_argument("--force", action="store_true", help="replace a snapshot with the same name")
    d = sub.add_parser("diff", help="list what is different")
    d.add_argument("good")
    d.add_argument("now")
    d.add_argument("--ignore", action="append", default=[], metavar="REGEX", help="skip lines that match 'section key'")
    d.add_argument("--all", action="store_true", help="no limit per section")
    d.add_argument("--json", action="store_true")
    sub.add_parser("list", help="show saved snapshots")
    a = p.parse_args()
    return {"save": cmd_save, "diff": cmd_diff, "list": cmd_list}[a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())

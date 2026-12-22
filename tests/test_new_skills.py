"""Logic of good-monday and slow-sensor, without ROS. tests/live checks the same on a running graph."""
import copy
import importlib.util
import json
import subprocess
import sys
from pathlib import Path

import pytest

SKILLS = Path(__file__).parents[1] / "skills"


def load(path):
    spec = importlib.util.spec_from_file_location(path.stem, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


SNAPSHOT = SKILLS / "good-monday" / "scripts" / "robot_snapshot.py"
snap, probe = load(SNAPSHOT), load(SKILLS / "slow-sensor" / "scripts" / "rate_probe.py")

GOOD = {
    "name": "good", "host": "robot", "time": "2026-12-21T09:00:00+0100",
    "clock": {"offset_ms": 0.3, "source": "server"},
    "topics": {"/points": {"rate_hz": 10.0, "age_ms": 105.0, "reliability": "best_effort"}, "/map": {"reliability": "reliable"}},
    "static_tf": {"base_link -> lidar": [0.3, 0, 0, 0, 0, 0, 1]},
    "parameters": {"/controller_server model_dt": 0.05, "/camera fps": 30, "/camera width": 640},
    "git": {"nav": "main abc, clean"}, "nodes": {"/controller_server": "running", "/camera": "running"},
}


def changes(edit):
    now = copy.deepcopy(GOOD)
    edit(now)
    return [(r[0], r[1], r[2]) for r in snap.compare(GOOD, now)]


def test_same_robot_gives_no_lines():
    assert changes(lambda n: None) == []


def test_normal_variation_is_ignored():
    def edit(n):
        n["clock"]["offset_ms"] = 0.9
        n["topics"]["/points"].update(rate_hz=9.7, age_ms=112.0)
        n["static_tf"]["base_link -> lidar"][0] = 0.3001
    assert changes(edit) == []


@pytest.mark.parametrize("edit, line", [
    (lambda n: n["clock"].update(offset_ms=180.0), ("clock", "CHANGED", "offset_ms")),
    (lambda n: n["topics"]["/points"].update(rate_hz=5.0), ("topics", "CHANGED", "/points rate_hz")),
    (lambda n: n["topics"]["/points"].pop("rate_hz"), ("topics", "SILENT", "/points")),
    (lambda n: n["topics"]["/points"].update(age_ms=900.0), ("topics", "CHANGED", "/points age_ms")),
    (lambda n: n["topics"].pop("/points"), ("topics", "MISSING", "/points")),
    (lambda n: n["static_tf"].update({"base_link -> lidar": [0.31, 0, 0, 0, 0, 0, 1]}), ("static_tf", "CHANGED", "base_link -> lidar")),
    (lambda n: n["parameters"].update({"/controller_server model_dt": 0.1}), ("parameters", "CHANGED", "/controller_server model_dt")),
    (lambda n: n["git"].update(nav="main abc, 1 uncommitted"), ("git", "CHANGED", "nav")),
])
def test_each_change_gives_exactly_one_line(edit, line):
    assert changes(edit) == [line]


def test_lost_node_is_one_line_not_one_per_parameter():
    def edit(n):
        del n["nodes"]["/camera"], n["parameters"]["/camera fps"], n["parameters"]["/camera width"]
    assert changes(edit) == [("nodes", "MISSING", "/camera")]


def test_random_name_parts_are_removed():
    assert snap.tidy("/static_transform_publisher_DXLPOp14ac9k0GvZ") == snap.tidy("/static_transform_publisher_pJBFYQzlWJZU4brE")
    assert snap.tidy("/transform_listener_impl_5581ab3c") == snap.tidy("/transform_listener_impl_77aa01ff")
    assert snap.tidy("/camera_1") == "/camera_1"


def test_secrets_are_recognised():
    assert all(snap.SECRET.search(k) for k in ("password", "ntrip.passwd", "api_key", "auth_token"))
    assert not snap.SECRET.search("max_range")
    assert snap.URL_LOGIN.sub("://<hidden>@", "rtsp://bob:pw@cam/1") == "rtsp://<hidden>@cam/1"


def test_diff_command_and_exit_codes(tmp_path):
    now = copy.deepcopy(GOOD)
    now["parameters"]["/controller_server model_dt"] = 0.1
    for name, data in (("good", GOOD), ("now", now)):
        (tmp_path / f"{name}.robot.json").write_text(json.dumps(data))
    run = lambda *a: subprocess.run([sys.executable, SNAPSHOT, "--dir", tmp_path, "diff", *a], capture_output=True, text=True)
    assert run("good", "good").returncode == 0
    assert run("good", "absent").returncode == 2
    r = run("good", "now")
    assert r.returncode == 1 and "0.05  ->  0.1" in r.stdout
    assert run("good", "now", "--ignore", "model_dt").returncode == 0


def verdict(arrivals, expect, busy=(), own=0.1, counters=None):
    info = {"wall_s": 10.0, "own_cpu": own, "busy_threads": list(busy), "counters": counters or {}}
    return probe.judge(info, [(t, s, 1_000_000) for t, s in arrivals], expect)


def frames(hz, delay=0.01):
    return [(1000 + i / hz + delay, 1000 + i / hz) for i in range(int(10 * hz))]


def test_healthy():
    assert verdict(frames(30), 30)[:2] == ("OK HERE", 0)


def test_slow_source_waiting_for_the_sensor():
    v, code, why, _ = verdict(frames(15), 30)
    assert (v, code) == ("SLOW SOURCE", 1)
    assert any("1/2 of the expected" in w for w in why) and any("no thread is near a full core" in w for w in why)


def test_slow_source_with_a_full_thread():
    _, _, why, _ = verdict(frames(17), 30, busy=[(0.98, "camera_node", "decoder")])
    assert any("decoder" in w for w in why) and not any("no thread" in w for w in why)


@pytest.mark.parametrize("keep", [lambda i: i % 5 != 0, lambda i: i % 7 in (0, 1)])
def test_lost(keep):
    v, _, _, r = verdict([f for i, f in enumerate(frames(30)) if keep(i)], 30)
    assert v == "LOST" and r["stamp_rate_hz"] == pytest.approx(30, abs=0.5)


def test_lost_names_the_kernel_buffer():
    some = [f for i, f in enumerate(frames(30)) if i % 3]
    assert any("receive buffer overflowed 42" in w for w in verdict(some, 30, counters={"Udp RcvbufErrors": 42})[2])


def test_backlog():
    late = [(1000 + i / 15, 1000 + i / 30) for i in range(150)]
    v, _, why, _ = verdict(late, 30)
    assert v == "BACKLOG" and any("delay grows" in w for w in why)


def test_undecided_cases():
    assert verdict(frames(10), 30, own=0.95)[:2] == ("PROBE TOO SLOW", 2)
    assert verdict(frames(10)[:3], 30)[1] == 2
    assert verdict([(t, None) for t, _ in frames(10)], 30)[0] == "SLOW, CAUSE UNKNOWN"

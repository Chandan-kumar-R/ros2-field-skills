"""Each test injects one fault and checks that the script names it, or stays quiet on healthy data."""
import json
import re
import subprocess
import sys
from pathlib import Path

import pytest
from synthetic import make_bag, make_run

SCRIPTS = Path(__file__).parents[1] / "skills" / "ros2-robot-engineer" / "scripts"


def run(script, *args):
    r = subprocess.run([sys.executable, SCRIPTS / script, *map(str, args)], capture_output=True, text=True)
    assert "Traceback" not in r.stderr, r.stderr
    return r.returncode, r.stdout


@pytest.mark.parametrize("kw", [{}, {"mcap": True}, {"unit": "us", "field": "time"}])
def test_healthy_bag_passes(tmp_path, kw):
    code, out = run("bag_doctor.py", make_bag(tmp_path / "bag", **kw), "--expect", "/points:10", "--expect", "/imu/data:200")
    assert code == 0 and "[FAIL]" not in out


@pytest.mark.parametrize("kw, message", [
    ({"imu_offset": -2.0}, "arrival delays differ"),
    ({"lidar_offset": 37}, "TAI (37 s ahead"),
    ({"lidar_offset": -37}, "37 s behind UTC"),
    ({"lidar_offset": 18}, "GPS time"),
    ({"lidar_offset": 500 - 1.78e9}, "non-epoch clock"),
    ({"drop": 0.1}, "messages missing"),
    ({"field": "intensity", "unit": "s"}, "no per-point time field"),
    ({"gravity": 1.0}, "units are g"),
    ({"step_back": True}, "go backwards"),
])
def test_fault_fails_with_its_name(tmp_path, kw, message):
    code, out = run("bag_doctor.py", make_bag(tmp_path / "bag", **kw))
    assert code == 1
    assert any(message in line for line in out.splitlines() if line.startswith("[FAIL]")), out


@pytest.mark.parametrize("kw, message", [
    ({"still_start": False}, "not still"),
    ({"lidar_drift": 5e-4}, "clock drifts"),
    ({"imu_hz": 50}, "IMU rate is 50 Hz"),
])
def test_risk_warns(tmp_path, kw, message):
    code, out = run("bag_doctor.py", make_bag(tmp_path / "bag", **kw))
    assert code == 0 and re.search(rf"\[WARN\].*{message}", out), out


def test_short_offset_is_reported_as_a_blind_spot(tmp_path):
    """80 ms cannot be seen from arrival delay. The script must say so, not claim that all is well."""
    code, out = run("bag_doctor.py", make_bag(tmp_path / "bag", lidar_offset=0.08))
    assert code == 0 and "cannot reveal offsets shorter than about one scan" in out


def test_expect_fails_on_missing_and_slow_topics(tmp_path):
    bag = make_bag(tmp_path / "bag")
    assert run("bag_doctor.py", bag, "--expect", "/odometry:10")[0] == 1
    assert run("bag_doctor.py", bag, "--expect", "/points:20")[0] == 1


def test_json_output(tmp_path):
    run("bag_doctor.py", make_bag(tmp_path / "bag"), "--json", tmp_path / "out.json")
    assert json.loads((tmp_path / "out.json").read_text())["clouds"]["/points"]["unit"] == "ns"


def offset(out):
    return float(re.search(r"offset to add to the estimate : ([+-][\d.]+)", out)[1])


def test_offset_with_measured_lever_arm(tmp_path):
    ref, est = make_run(tmp_path)
    code, out = run("traj_align.py", ref, est, "--lever", -0.25, 0.08, 0.40, "--save", tmp_path / "run")
    assert code == 0 and offset(out) == pytest.approx(2.0, abs=0.03)
    assert (tmp_path / "run_est.tum").exists() and (tmp_path / "run_ref.tum").exists()


def test_uncorrected_lever_arm_is_refused(tmp_path):
    """A marker behind the robot looks like a delay. That must not be reported as a clean result."""
    code, out = run("traj_align.py", *make_run(tmp_path))
    assert code == 1 and "lever arm is likely" in out
    assert offset(out) == pytest.approx(2.0, abs=0.03)


def test_fitted_lever_arm(tmp_path):
    code, out = run("traj_align.py", *make_run(tmp_path), "--fit-lever")
    x, y = map(float, re.search(r"fitted\s+: \[([+-][\d.]+) ([+-][\d.]+)", out).groups())
    assert code == 0 and (x, y) == pytest.approx((-0.25, 0.08), abs=0.05)
    assert "not observable on axis z" in out


def test_drifting_clock_is_refused(tmp_path):
    code, out = run("traj_align.py", *make_run(tmp_path, clock_rate=1.0008), "--lever", -0.25, 0.08, 0.40)
    assert code == 1 and "halves disagree" in out


def test_constant_speed_is_refused(tmp_path):
    code, out = run("traj_align.py", *make_run(tmp_path, constant=True))
    assert code == 1 and ("AMBIGUOUS" in out or "No usable correlation" in out)

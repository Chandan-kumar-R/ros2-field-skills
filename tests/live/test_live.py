"""Run both tools against a running ROS 2 graph. Needs a sourced ROS 2 environment."""
import subprocess
import sys
import time
from pathlib import Path

import pytest

HERE = Path(__file__).parent
SKILLS = HERE.parents[1] / "skills"
SNAPSHOT = SKILLS / "good-monday" / "scripts" / "robot_snapshot.py"
PROBE = SKILLS / "slow-sensor" / "scripts" / "rate_probe.py"


@pytest.fixture
def driver():
    running = []

    def start(mode):
        running.append(subprocess.Popen([sys.executable, HERE / "fake_driver.py", mode], stderr=subprocess.DEVNULL))
        time.sleep(2)

    yield start
    for p in running:
        p.terminate()
        p.wait()


def run(*args):
    r = subprocess.run([sys.executable, *map(str, args)], capture_output=True, text=True, timeout=90)
    assert "Traceback" not in r.stderr, r.stderr
    return r.returncode, r.stdout


@pytest.mark.parametrize("mode, code, words", [
    ("ok", 0, ["OK HERE"]), ("slow", 1, ["SLOW SOURCE", "no thread is near a full core"]),
    ("cpu", 1, ["SLOW SOURCE", "fake_driver.py uses"]), ("skip", 1, ["LOST"]),
])
def test_probe_names_the_cause(driver, mode, code, words):
    driver(mode)
    got, out = run(PROBE, "/points", "--expect", 10, "--seconds", 6)
    assert got == code and all(w in out for w in words), out


def test_snapshot_finds_what_changed(driver, tmp_path):
    store = ("--dir", tmp_path)
    driver("ok")
    code, out = run(SNAPSHOT, *store, "save", "good", "--expect", "/points:10")
    assert code == 0, out
    assert "hunter2" not in next(tmp_path.glob("good.*.json")).read_text()
    run(SNAPSHOT, *store, "save", "again")
    assert run(SNAPSHOT, *store, "diff", "good", "again")[0] == 0


def test_snapshot_refuses_a_sick_robot(driver, tmp_path):
    driver("slow")
    code, out = run(SNAPSHOT, "--dir", tmp_path, "save", "good", "--expect", "/points:10")
    assert code == 1 and "not healthy" in out and not list(tmp_path.iterdir())

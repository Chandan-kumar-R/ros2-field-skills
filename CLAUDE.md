# Working on this repository

Three Claude skills for real ROS 2 robots, shipped as one plugin that is also its own marketplace. Users read README.md. This file is for whoever edits the repo.

## Layout

- `skills/ros2-robot-engineer`: the general skill. Loop, routing table, topic guides, `bag_doctor.py`, `traj_align.py`, a node template.
- `skills/good-monday`: save a healthy robot, later list what changed. `robot_snapshot.py`.
- `skills/slow-sensor`: why a driver is slower than promised. `rate_probe.py`, `middleware.md`, a Fast DDS profile.
- `docs/how-it-works.md`: the maths and measurements behind the tools. Keep them out of the README.
- `tests`: fault injection without ROS. `tests/live`: the same tools on a running ROS 2 graph.

## Rules

- **No claim without a measurement or a source.** Numbers in the docs come from a run or from package source. If you change one, run it again. If a claim turns out wrong, correct every file that repeats it (`grep` for it), not only the one you are in.
- **Say what is not covered.** Each tool states its blind spots. Keep that when you add a feature.
- **Every new check needs a test that injects the fault**, and one that shows it stays quiet on healthy data. A restart of the same robot must give no differences.
- Scripts only listen and read. They must never publish, set parameters or change a system setting.
- `bag_doctor.py` and `traj_align.py` must run without ROS. The other two need `rclpy`, but their `compare` and `judge` functions must stay importable without it.
- Exit codes: 0 good, 1 problem found, 2 could not decide.
- Keep each SKILL.md short and move detail to `references/`. The `description` says when to use the skill, not how it works, and must not overlap with the other two.
- **Nothing from a private or work project:** no values, places, hardware set-ups or results, also not as test data or as an example. Use round, invented numbers in tests.
- **Write for any robot, sensor and algorithm.** Give the general check first and name a product only as an example. Do not build a guide around one setup.
- Plain English, short sentences, no em dashes. No names of employers, clients or private projects.
- Raise `version` in `.claude-plugin/plugin.json` for every release. Installed copies only update when it changes.

## Check before a commit

```bash
pip install -r tests/requirements.txt                          # in a virtual environment
python3 -m pytest tests --ignore=tests/live
claude plugin validate .

source /opt/ros/humble/setup.bash                              # in another shell
python3 -m pytest tests/live
(cd skills/ros2-robot-engineer/assets && python3 -m pytest test_processing_node.py)
```

## Things that look odd but are on purpose

- **`traj_align.py` finds the clock offset and the marker position together.** Fitting the offset alone gives a wrong answer whenever the tracked point is not at the centre of the robot. `docs/how-it-works.md` shows it with numbers.
- **`rate_probe.py` uses the 10th percentile of the gaps between stamps**, not the median. The median fails when more than half of the frames are lost.
- **The guides say: tune DDS buffers first, change the middleware second.** The measurements are in `skills/slow-sensor/references/middleware.md`.
- **`good-monday` partly does the same as the `ros2-snapshot` tool**, so that one command gives one complete list. The README credits it.

What is missing or untested is listed under "Known limits" in the README. Keep that list honest and up to date.

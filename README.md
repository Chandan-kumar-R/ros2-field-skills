<div align="center">

**Three Claude skills for ROS 2 robots in the field: build and debug with proof, find what changed, and find out why a sensor is slow.**

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="assets/banner-dark.svg">
  <img src="assets/banner-light.svg" width="640" alt="ros2-field-skills: Claude skills for ROS 2 robots">
</picture>

[![tests](https://github.com/Chandan-kumar-R/ros2-field-skills/actions/workflows/test.yml/badge.svg)](https://github.com/Chandan-kumar-R/ros2-field-skills/actions/workflows/test.yml) ![ROS 2](https://img.shields.io/badge/ROS_2-tested_on_Humble-22314E) ![Python](https://img.shields.io/badge/python-3.10+-3776AB) ![License](https://img.shields.io/badge/license-Apache_2.0-green)

[Install](#install) . [How to use](#how-to-use) . [For the nerds](#for-the-nerds)

</div>

---

## What are these skills for?

Ask Claude why your robot's odometry drifts and it may suggest new parameters first. On real robots the cause is often somewhere else: two clocks that disagree, an IMU message that never arrives, a buffer that is too small. Tuning hides these faults instead of fixing them.

These skills give Claude a different habit: **measure first, change one thing, and show the number before and after.**

| Skill | The question it answers | Example |
|---|---|---|
| [`ros2-robot-engineer`](skills/ros2-robot-engineer/SKILL.md) | How do I build, debug or evaluate this? | "The map smears when the robot turns" |
| [`good-monday`](skills/good-monday/SKILL.md) | It worked before. What changed? | "It worked at the demo and now it wobbles" |
| [`slow-sensor`](skills/slow-sensor/SKILL.md) | The driver promises 30 Hz. Why do I get 9? | "My camera runs at 9 Hz instead of 30" |

You install them together, and Claude picks the one that fits. `ros2-robot-engineer` is the general one.

It covers:

| Area | Examples |
|---|---|
| **Building** | Nodes, packages, launch files, parameters, tests |
| **Odometry and SLAM** | Any algorithm: wheel, visual, visual-inertial, 2D and 3D LiDAR, LiDAR-inertial, sensor fusion, vendor SDKs |
| **Sensors** | LiDAR, IMU, cameras, depth, thermal, GNSS, calibration between sensors |
| **Navigation** | Nav2 wobble, missing replanning, waypoints, costmaps |
| **System** | Clock sync, TF, DDS and QoS, slow topics, load on embedded computers |
| **Evaluation** | Comparing algorithms, accuracy against any ground truth (ATE and RPE with `evo`) |

> [!WARNING]
>It is **not** for ROS 1 migration, MoveIt, PX4 tuning or training RL policies.

## Table of contents

- [Install](#install)
  - [Claude Code](#claude-code)
- [How to use](#how-to-use)
  - [Just describe the problem](#just-describe-the-problem)
  - [Good Monday: save the healthy robot](#good-monday-save-the-healthy-robot)
  - [Slow sensor: find where the frames go](#slow-sensor-find-where-the-frames-go)
  - [Record a good bag](#record-a-good-bag)
  - [What you get back](#what-you-get-back)
  - [Use the scripts without Claude](#use-the-scripts-without-claude)
- [For the nerds](#for-the-nerds)
  - [The loop](#the-loop)
  - [What is loaded, and when](#what-is-loaded-and-when)
  - [How the tools decide](#how-the-tools-decide)
  - [How it is tested](#how-it-is-tested)
  - [Known limits](#known-limits)
- [Contributing](#contributing)
- [Credits](#credits)
- [License](#license)

## Install

### Claude Code

Start Claude Code and run these two commands, one at a time:

```text
/plugin marketplace add Chandan-kumar-R/ros2-field-skills
```

```text
/plugin install ros2-field-skills@ros2-field-skills
```

The first adds this repository as a marketplace. The second installs all three skills from it. If Claude Code asks you to reload, run `/reload-plugins`.

> [!NOTE]
> **Check that it worked:** type `/ros2-field-skills` and look for the three skills in the list.

<details>
<summary>Install from your shell instead</summary>

```bash
claude plugin marketplace add Chandan-kumar-R/ros2-field-skills
claude plugin install ros2-field-skills@ros2-field-skills
claude plugin list
```

To share it with everyone who works in one repository, add `--scope project` to the install command.

</details>

<details>

<summary>Claude app (web and desktop)</summary>

1. Open **Plugins** in the sidebar, or go to [claude.ai/plugins](https://claude.ai/plugins).
2. Choose **Add**, then **Add marketplace**.
3. Enter `Chandan-kumar-R/ros2-field-skills`.
4. Find **ROS 2 Field Skills** and add it.

On a Team or Enterprise plan, an administrator may have to allow this.

In the app, Claude can only see files you attach or folders you connect. For work on a robot or a workspace, Claude Code is the better place.

</details>

<details>
<summary>Update or remove</summary>

```bash
claude plugin marketplace update ros2-field-skills           # fetch the latest listing
claude plugin update ros2-field-skills@ros2-field-skills
claude plugin uninstall ros2-field-skills@ros2-field-skills
```
</details>

## How to use

### Just describe the problem

You do not need a special command, and it does not matter which robot, sensor or algorithm you use. Say what you see, and Claude loads the right skill.

| You want to | Say something like |
|---|---|
| **Fix something** | "My robot's position jumps when it turns." |
| **Find missing data** | "My SLAM node starts but publishes nothing." |
| **Find what changed** | "Navigation worked last week. Now the robot hits corners." |
| **Speed up a sensor** | "The camera should give 30 Hz but I get 9." |
| **Build something** | "Write a node that filters my point cloud, with a test." |
| **Check a recording** | "Is this bag good enough for SLAM?" |
| **Compare** | "Which of these two odometry topics is more accurate?" |
| **Set up a new sensor** | "I added an IMU. Check that time, units and frames are right." |

**You get a better answer if you add three things:**

1. **where the data is:** a bag, a workspace or a running robot,
2. **what you expected and what you got,** with a number if you have one,
3. **what changed** since it last worked, if it ever did.

```text
My robot's position jumps when it turns. I use <package> with <sensors> on ROS 2 <distro>.
Workspace: <path>. Bag: <path>. It started after <change>.
```

To call one yourself, type `/ros2-field-skills:ros2-robot-engineer`, `/ros2-field-skills:good-monday` or `/ros2-field-skills:slow-sensor`, followed by your request.

### Good Monday: save the healthy robot

On a day when everything works, ask Claude:

```text
The robot works well right now. Save it as good-monday.
```

When it stops working:

```text
It worked on Monday and now it does not. Compare it with good-monday.
```

Claude saves the robot again and lists only what is different. This is output from a simulated robot that we broke on purpose:

```text
topics
  MISSING  /camera/camera_info
  CHANGED  /points rate_hz
           10.07  ->  4.98   (rate)

static_tf
  CHANGED  base_link -> lidar
           [0.3, 0.0, ...]  ->  [0.31, 0.0, ...]   (moved 10.0 mm, turned 0.00 deg)

parameters
  CHANGED  /controller_server model_dt
           0.05  ->  0.1

git
  CHANGED  src/nav
           main 4df001ca80, clean  ->  main 4df001ca80, 1 uncommitted, sha1 6ce4a73ae7
```

**It only helps if you save while the robot is healthy.** Make it a habit after each good test day, and run it on every computer of the robot.

> [!NOTE]
> Parameters with names like password or token are stored as `<hidden>`. A snapshot still describes your robot, so read it before you share it.

### Slow sensor: find where the frames go

```text
My camera driver should publish 30 Hz but I get 9. Find out why.
```

Claude checks what the sensor promises in its current mode, then measures where the frames disappear:

| Verdict | Meaning | What helps |
|---|---|---|
| `SLOW SOURCE` | The frames were never made | Sensor mode, exposure, cable, USB speed, a full CPU thread, driver code |
| `BACKLOG` | They arrive later and later | The slow step in the driver |
| `LOST` | They were made and then dropped | DDS buffers, network settings, and only then another middleware |

This comes first because the fixes do not overlap. A new middleware does nothing for a camera that sits on a USB 2 port.

### Record a good bag

A bag is the most useful thing you can give it. Thirty seconds is enough:

1. Stand still for 5 seconds. Odometry systems estimate gravity and gyro bias here.
2. Drive with turns, stops and changes of speed. Constant speed carries no timing information.
3. Record the raw sensor topics and TF:

```bash
ros2 bag record -o run1 /points /imu/data /tf /tf_static /odom
```

No bag? You can still ask. Claude should then tell you which parts are untested.

### What you get back

```text
Cause or change:  one sentence
Evidence:         command, number before, number after
Not proven:       what this does not show (other bags, the real robot, other speeds)
Next:             the one most useful check
```

> [!WARNING]
> The skills tell Claude to ask before anything that can move the robot. That is an instruction, not a safety system. Keep someone at
> the emergency stop, and read commands before you approve them.

### Use the scripts without Claude

All scripts only listen and read. The two for bags and trajectories run without ROS installed.

```bash
git clone https://github.com/Chandan-kumar-R/ros2-field-skills
cd ros2-field-skills/skills/ros2-robot-engineer
python3 -m venv ~/.venvs/rosdebug
~/.venvs/rosdebug/bin/pip install rosbags numpy evo
```

**Check a bag** for clock offsets, gaps, bad point times and wrong IMU units:

```bash
env -u PYTHONPATH ~/.venvs/rosdebug/bin/python scripts/bag_doctor.py ~/bags/run1 --expect /points:10 --expect /imu/data:200
```

```text
[FAIL] /points / /imu/data: LiDAR and IMU arrival delays differ by -1.890 s (0 to 0.20 s is plausible)
       Probable clock offset between the two sensors, the most damaging fault for LiDAR-inertial odometry.
```

**Align a trajectory** with a reference that has its own clock, such as motion capture or RTK GNSS. `--lever` is where the tracked point sits on the robot, in metres:

```bash
env -u PYTHONPATH ~/.venvs/rosdebug/bin/python scripts/traj_align.py ref.txt odometry.tum --lever -0.25 0.08 0.40 --save run1
```

The script prints the `evo_ape` command to run next.

**Save and compare a robot, or probe a topic**, on the robot with ROS 2 sourced (from the root of this repository):

```bash
python3 skills/good-monday/scripts/robot_snapshot.py save good-monday --ws ~/ws --expect /points:10
python3 skills/good-monday/scripts/robot_snapshot.py save now --ws ~/ws
python3 skills/good-monday/scripts/robot_snapshot.py diff good-monday now

python3 skills/slow-sensor/scripts/rate_probe.py /points --expect 10
```

For every script, exit code 0 means good, 1 means a problem was found, and 2 means that it could not decide. So they also work in CI.

`env -u PYTHONPATH` keeps a sourced ROS environment from replacing the packages in the virtual environment. Do not install a newer numpy in the system Python: it can break `cv_bridge` and other ROS packages.

## For the nerds

### The loop

```mermaid
flowchart LR
    A[Get a command<br/>that can fail] --> B[Look up facts,<br/>ask for decisions]
    B --> C[Check from<br/>the bottom up]
    C --> D[Smallest change<br/>that works]
    D --> E[Run the same<br/>command again]
    E -->|still red| C
    E -->|green| F[Report the evidence<br/>and what is not proven]
```

"From the bottom up" is a fixed order: **time, transport, frames, data, load, algorithm.** A fault in a low layer looks like a tuning problem in every layer above it, so the search stops at the first layer that fails. After three failed fixes it starts again from the bottom.

### What is loaded, and when

Skills cost context, so only the parts that are needed get loaded. `claude plugin details` estimates about 390 tokens in every session for all three, and 1,000 to 1,700 more when one triggers. Reference files come on top of that when Claude opens them.

```text
.claude-plugin/              marketplace and plugin manifests
skills/
├── ros2-robot-engineer/
│   ├── SKILL.md             the loop and a routing table, loaded when the skill triggers
│   ├── references/          one file per topic, loaded only when the task needs it:
│   │                        building, odometry-and-slam, lidar-inertial, time-sync,
│   │                        trajectory-evaluation, perception, nav2, transport-and-load
│   ├── scripts/             bag_doctor.py, traj_align.py: run without being read into context
│   └── assets/              a tested node to copy, and its test
├── good-monday/
│   ├── SKILL.md
│   └── scripts/             robot_snapshot.py
└── slow-sensor/
    ├── SKILL.md
    ├── references/          middleware.md
    ├── scripts/             rate_probe.py
    └── assets/              fastdds_large_messages.xml
docs/                        how the tools decide, with measurements
tests/                       fault injection; tests/live runs on a real ROS 2 graph
```

### How the tools decide

Three questions come up when people read the code: why does the trajectory tool fit two things at once, how can a probe tell a slow sensor from lost messages, and where do the numbers in the guides come from? The answers, with the maths and the measurements, are in **[docs/how-it-works.md](docs/how-it-works.md)**. You do not need them to use the skills.

### How it is tested

The tests inject one known fault at a time and check that the script names it. They also check that it stays quiet on healthy data, and that it admits what it cannot see.

```bash
pip install -r tests/requirements.txt
python3 -m pytest tests --ignore=tests/live                   # no ROS needed

source /opt/ros/humble/setup.bash
python3 -m pytest tests/live                                  # snapshot and probe on a running graph
cd skills/ros2-robot-engineer/assets
python3 -m pytest test_processing_node.py                     # node template, on real topics
```

Faults covered: sensor clock offset, TAI, GPS and uptime clocks, drift, dropped scans, stamps that go backwards, missing point time, IMU in g, slow IMU, moving start, uncorrected lever arm, drifting reference clock, constant speed, a slow sensor, a full CPU thread, a driver that skips frames, a growing queue, and each kind of change that a snapshot should find. A restart of the same healthy robot must give no differences.

### Known limits

- **A LiDAR-IMU offset shorter than one scan (about 100 ms) is invisible to `bag_doctor.py`.** It compares arrival delay, not motion. Use LI-Init or a similar tool.
- `traj_align.py` needs changes of speed. It reports constant-speed runs as ambiguous.
- `robot_snapshot.py` does not see firmware, moving transforms, services, actions or anything mechanical.
- The middleware numbers come from one small computer with Python nodes. Measure your own with `rate_probe.py`.
- Live tests ran on ROS 2 Humble. Jazzy is in the CI configuration, but has not been checked by hand.
- The fault tests use synthetic data. The scripts have not yet been validated on a large set of real LiDAR-inertial recordings.
- **There is no benchmark yet of Claude with these skills against Claude without them.** If you run one, please share it, also if the result is bad.
- Odometry and SLAM: the checks are general, but only five LiDAR-inertial packages were read in detail. For others, Claude uses the black box check.
- Package behaviour was read from specific branches. The skills tell Claude to check your installed version.

## Contributing

The most valuable contribution is a fault that cost you days and is not documented anywhere. Open an issue with:

1. the symptom, as you first saw it,
2. what you wrongly suspected,
3. the real cause, and the measurement that proved it.

For code: add a test that injects the fault and fails without your change. Raise `version` in `.claude-plugin/plugin.json`, because installed copies only update when it changes.

## Credits

The working rules were inspired by these general skills, rewritten for robots:

- [mattpocock/skills](https://github.com/mattpocock/skills): build a command that can fail before anything else, and look up facts instead of asking
- [obra/superpowers](https://github.com/obra/superpowers): no claim of success without fresh evidence
- [andrej-karpathy-skills](https://github.com/multica-ai/andrej-karpathy-skills): surgical changes
- [ponytail](https://github.com/DietrichGebert/ponytail): use what exists before writing something new
- [addyosmani/agent-skills](https://github.com/addyosmani/agent-skills): check the source for the installed version

For the ROS graph alone, or to write old parameter values back, see [ros2-snapshot](https://github.com/fitzyracing1/ros2-snapshot). It had the idea of comparing two snapshots before `good-monday`, which adds clocks, rates, transforms, code, hardware and system settings.

Built on [rosbags](https://gitlab.com/ternaris/rosbags) and [evo](https://github.com/MichaelGrupp/evo).

## License

[Apache License 2.0](LICENSE)

This is an independent community project. It is not affiliated with or endorsed by Anthropic or Open Robotics. Claude is a trademark of Anthropic. ROS is a trademark of Open Robotics.

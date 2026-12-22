---
name: good-monday
description: Use when a ROS 2 robot worked before and does not now, or behaves differently and nobody knows why. "It worked yesterday", "nothing changed", a robot back from the field, a demo or another team, after an update, a hardware swap or a merge. Also use when a ROS 2 robot has just worked well and its state should be saved for later comparison, or before a risky change.
compatibility: Saving needs a sourced ROS 2 environment on the robot. Comparing needs only Python 3.10+.
---

# Good Monday: what changed since it worked?

A robot that worked on Monday and fails on Thursday usually has no "wrong" value, only a different one. General checks do not find that. A comparison with the healthy robot does. So save the robot while it is healthy, and compare before theorising.

## When it works: save

```bash
python3 scripts/robot_snapshot.py save good-monday \
    --ws ~/ws --file '~/ws/src/**/calib*.yaml' --expect /points:10 --expect /odom:50
```

- `--expect` refuses to save a robot that is not healthy. Use it every time: a bad baseline is worse than none.
- Run it on **every computer** of the robot. Clocks, packages, power mode and USB links belong to one computer.
- Save with the full stack running and the robot standing still, in the same state each time.
- Suggest saving after every good demo or test day, and before an update. Nobody remembers it later, so offer to put it at the end of the team's launch or shutdown script.

It measures topic rates by subscribing for 6 s. On a heavily loaded robot add `--no-rates`.

## When it fails: save again and compare

```bash
python3 scripts/robot_snapshot.py save now --ws ~/ws --file '~/ws/src/**/calib*.yaml'
python3 scripts/robot_snapshot.py diff good-monday now
```

No earlier snapshot? Say so, and use the next best things: `git log` and `git status` in each repository, `/var/log/apt/history.log`, the parameters recorded in an old bag or log, a second robot of the same type (compare the two), and one question to the user: who touched it last, and for what?

## Read the result

Sections are printed with the most frequent causes first. Then:

1. **Start with what is missing or silent**, not with what changed. A missing topic often explains five changed values.
2. **Separate cause from effect.** A lower rate is usually an effect. A changed parameter, file, commit, USB speed or power mode is a cause. For every effect, look for a cause in the same list.
3. **Match with time and people.** A changed calibration file with a date, or an uncommitted edit, has an author. Ask before undoing it: it may be a deliberate fix.
4. **Prove it.** Put one difference back, test, and keep the rest. If the fault does not disappear, restore that change and take the next one. Halve the list when it is long.
5. **An empty list is a result too.** Then the cause is outside this list: cable, connector, dirty lens, mount, battery, surroundings, or load over time.

A difference is a suspect, not a verdict. Do not report "the cause is X" until putting X back fixes the fault.

If the difference is a topic rate, continue with the `slow-sensor` skill. For clocks, transforms, odometry and Nav2, continue with `ros2-robot-engineer`.

## What is compared

| Section | Finds |
|---|---|
| clock | Lost time sync, large offset |
| topics | Missing, silent or slower topics, changed QoS, **message age**: a jump here often means that two computers disagree on the time |
| static_tf | Sensors that moved, in millimetres and degrees |
| parameters | Every parameter of every node |
| files | Content of the files given with `--file`, such as calibration |
| git | Branch, commit and **uncommitted edits** in each repository |
| system | Kernel, CPU governor, Jetson power mode, network buffers, USB and Ethernet speed |
| environment, packages, nodes | RMW and DDS settings, ROS and driver versions, running nodes |

Not covered: `/tf` that moves, services, actions, firmware inside sensors, and anything mechanical.

## Care

- Saving only listens and reads. Putting a value back changes the robot: ask first, and do it standing still.
- Parameters with names like password or token are stored as `<hidden>`, but a snapshot still describes the robot's software. Do not publish one without reading it.
- `--ignore REGEX` hides lines that always differ. Add only what has been understood.

For only the ROS graph, or to push old parameter values back to running nodes, see the separate tool [ros2-snapshot](https://github.com/fitzyracing1/ros2-snapshot).

# Odometry and SLAM, any algorithm

Contents: check any package as a black box, what each family needs, symptoms that apply to all, reading the source, comparing algorithms.

Start here for every odometry, localisation or SLAM problem, whatever the package. For LiDAR with an IMU, continue with `lidar-inertial.md`.

## 1. Check the package as a black box

This needs no source code, so it also works for vendor SDKs and packages this skill has never seen. Run the node on a bag or on the robot and answer six questions.

| Question | Command | Healthy |
|---|---|---|
| What does it read and write? | `ros2 node info /node` | The topics you expect. A default name left in the configuration is common |
| Does every input arrive? | `ros2 topic info -v /input` for each | One publisher at least, and a reliability that matches |
| Is the output stamped with sensor time? | `ros2 topic echo --once --field header` on the input and the output | The output stamp equals an input stamp, or lies within the same scan or frame |
| Is the output in the right frames? | the same output, and `child_frame_id` | `frame_id` and `child_frame_id` filled, and existing in TF |
| Does it keep up? | rate of the output against the rate of the input | Equal, or a fixed ratio that the configuration explains |
| Who publishes the transform? | `ros2 topic info -v /tf` | One node for each parent and child pair. Two odometry nodes that both publish `odom -> base_link` make the robot jump |

If the output carries today's time while a bag from last week is playing, the node stamps with `now()`: replay with `use_sim_time`, or fix the node. Until that is right, no evaluation and no fusion can be trusted.

## 2. Know what the family needs

Ask which family the package belongs to. Its needs follow from that, not from its name.

| Family | Examples | Cannot work without | Typical failure | First test |
|---|---|---|---|---|
| Wheel or leg odometry | robot base driver | Right wheel radius and track width, no slip | Heading error that grows with every turn | Drive a square both ways and compare the end points |
| Sensor fusion (EKF, UKF) | robot_localization | Honest covariances, each quantity fused once, all frames in TF | Jumps or slow lag: two sources disagree, or a covariance is zero | Switch the inputs on one at a time |
| 2D LiDAR SLAM | slam_toolbox, Cartographer | A level scan, usable odometry | Double walls after a loop, "queue is full" when TF is late | Look at the scan in the `odom` frame while turning on the spot |
| 3D LiDAR odometry | KISS-ICP, LeGO-LOAM | Point times when moving fast, structure in all directions | Slides along corridors and open fields | Is the error along one direction only? |
| LiDAR-inertial | FAST-LIO, LIO-SAM, GLIM, DLIO | One clock, point times, IMU in SI units, right extrinsic | Smears in turns, diverges at the start | `scripts/bag_doctor.py` |
| Visual odometry and SLAM | ORB-SLAM3, stereo odometry | Texture, light, sharp images, good intrinsics | Track lost in turns and at plain walls. Monocular has no true scale | Count tracked features when it fails |
| Visual-inertial | VINS-Fusion, OpenVINS | Camera-IMU time offset and extrinsic, IMU noise values, motion to initialise | Diverges at the start or during constant motion | Replay from a moment with rich motion, then check the time offset |
| RGB-D and graph SLAM | RTAB-Map | Colour and depth in sync and registered, right depth scale | Wrong loop closure bends the whole map | Run with loop closure off and compare |
| Vendor odometry | robot SDK, camera SDK | Its hidden assumptions | Resets, own frames and stamps | The black box check above |

Differences that matter:

- **Standing still at the start** helps most LiDAR-inertial systems. Many visual-inertial systems need **motion** to initialise. Do not carry the advice from one to the other.
- **Extrinsics have a direction.** `T_imu_cam` and `T_cam_imu` are inverses, and packages differ. Test with a known point or with gravity, do not trust the name.
- **Local and global are different jobs.** Odometry is smooth and drifts. SLAM and GNSS are right in the long run and may jump. Controllers need the smooth one (`odom`), planners the global one (`map`). A jump in `map -> odom` is normal, a jump in `odom -> base_link` is a fault.

## 3. Symptoms that apply to every algorithm

| Symptom | Look at first |
|---|---|
| No output at all | Input names, QoS, missing transform, waiting for initialisation. Read the first 20 log lines |
| Fine at first, then runs away | Missing data at that moment, a fast turn, no structure or texture. Find the exact time and look at the raw data |
| Drifts in one direction only | Geometry or texture does not constrain that direction. Tuning cannot add information, another sensor can |
| Good in turns, wrong in distance | Scale: wheel radius, stereo baseline, depth unit |
| Good in distance, wrong in heading | Extrinsic yaw, gyro bias, track width |
| Different result on each run | Dropped messages, or load. Replay slower: if the result improves, the computer is too slow |
| Works on the public dataset, not on your robot | Your data or configuration, not the algorithm. Compare the two bags with `bag_doctor.py` |

The last row is the fastest way to split a problem: run the package on its own example data first. If that fails, the installation is wrong. If it works, the difference between the two bags is the suspect list.

## 4. Read the source when the black box is not enough

Look in the node file, not in the maths. Four things decide most integration faults:

1. where it subscribes, and with which QoS,
2. what it writes into `header.stamp` of the output,
3. how it reads the time of each point or image, and in which unit,
4. how it applies the extrinsic: `p_imu = T * p_sensor` or the inverse.

Searching the whole repository for `now()` or `extrinsic` gives many false hits (visualisation, tests) and misses names such as `T_imu_cam`, `baselink2lidar` or `td`. Start at the publisher of the odometry topic and work backwards.

## 5. Comparing or choosing an algorithm

- The sensors, the surroundings and the computer decide more than the ranking in a paper. Choose the family first.
- Use the same bags, the same metric and the same alignment for all (`trajectory-evaluation.md`). Give each a fair configuration, and write down how long you tuned each.
- Always include a simple baseline. If the complex system does not beat it clearly on your data, take the simple one.
- Report failures as failures. An average over the runs that survived hides the result that matters.
- Check the licence before you build a product on it.

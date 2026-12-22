# Building nodes and packages

Contents: before writing, node rules, C++ or Python, parameters and launch, tests, review checklist.

## Before writing

1. Search for an existing package or component. Cropping, voxel filtering, transforming, throttling, time synchronisation and image rectification already exist (`pcl_ros`, `topic_tools`, `message_filters`, `image_proc`, `robot_localization`).
2. Write the contract first: input topics with type, QoS and frame; output topics with stamp and frame; rate; what happens when an input is late, missing or invalid.
3. Record or find a bag containing the inputs. It is the test data.

## Node rules

- **Stamp:** copy `header.stamp` from the input. For fused output, use the time the estimate is valid for. `now()` is only right for data created at that moment.
- **Frame:** set `frame_id` to the frame the numbers are in. Transform with the message's stamp, not the latest transform.
- **QoS:** subscribe to sensors as best effort, because it matches every publisher. Publish results as reliable. Use transient local for data sent once (maps, static configuration), on both sides.
- **Callbacks:** a callback must finish faster than its input arrives. Move slow work to its own callback group with a multi-threaded executor, or keep only the newest message. Never call `sleep` or wait on a service inside a callback of a single-threaded executor.
- **Units:** SI only: m, rad, m/s^2, rad/s (REP 103). Convert at the driver, nowhere else.
- **Bad input:** drop it and log the reason, throttled. Check for empty clouds, NaN, and missing fields.
- **Logic apart from ROS:** put the maths in a plain function or class that takes and returns data. It can then be tested without a graph.
- **Commands to the robot:** include a timeout that stops the robot when input goes stale, and limit speed and acceleration.

`assets/processing_node.py` shows these for one input and one output.

## C++ or Python

Python for glue, analysis, low-rate logic and prototypes. C++ for clouds and images at sensor rate, for control loops, and for composition with intra-process communication. Measure before rewriting: vectorised numpy is often fast enough, a Python loop over points never is. For C++, build with `-DCMAKE_BUILD_TYPE=Release`, since colcon does not do this by default.

## Parameters and launch

- Declare every parameter with a default and a range. Values belong in a YAML file under `config/`, not in launch code.
- A YAML block applies only if its node name matches, namespace included. Otherwise it is ignored without an error. Use `/**:` for all nodes, and confirm with `ros2 param dump /node`.
- Expose `use_sim_time` in each launch file and pass it to every node.
- Install `launch/`, `config/` and `urdf/` in `CMakeLists.txt` or `setup.py`. "Works from source, not after install" is usually this.
- Remap topics in launch, not in code.

## Tests worth having

1. The plain function, with values worked out by hand, not by the same code.
2. The node: publish one message, check the content, the frame **and the stamp**. Run it for best effort and reliable publishers.
3. A replay of a short real bag in CI, checked with `bag_doctor.py --expect`.

Break the code on purpose once and see the test fail. A test that has never failed proves little.

```bash
colcon build --packages-up-to my_pkg --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash          # in a new shell, after sourcing the underlay
colcon test --packages-select my_pkg && colcon test-result --verbose
```

## Build trouble

- "Package not found" after a build: the workspace is not sourced, or an overlay hides it. Check `ros2 pkg prefix my_pkg`.
- Old behaviour after a change: Python files without `--symlink-install`, or two workspaces with the same package.
- Interfaces not found: build the interface package first and source again.
- Remove `build/ install/ log/` as a last step, after noting the error. Never `sudo colcon`.
- Mixing pip, conda and apt Python packages: compare `python3 -c "import numpy; print(numpy.__version__, numpy.__file__)"` inside and outside the node.

## Review checklist

Stamp copied? Frame right? QoS matches the real driver? Callback time below the input period? Parameters declared and loaded? Stops when input stops? Dependencies in `package.xml`? Test that fails when the stamp is wrong?

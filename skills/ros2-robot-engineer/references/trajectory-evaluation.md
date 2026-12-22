# Trajectory evaluation

Contents: procedure, choosing alignment, position-only ground truth, metrics, RTK, what to report.

## Procedure

```bash
unset PYTHONPATH; source ~/.venvs/rosdebug/bin/activate      # environment from SKILL.md, includes evo
# 1. Export the estimate. evo reads Odometry, PoseStamped, PoseWithCovarianceStamped, PointStamped, TransformStamped and TF
evo_traj bag2 <bag> /odometry --save_as_tum
# 2. Clock offset and lever arm
python3 scripts/traj_align.py ref.txt odometry.tum --lever X Y Z --save run1
# 3. Metrics: use the evo_ape line the script prints
```

Do step 2 even when both clocks "should" agree. A 0.1 s offset at 1 m/s is a 10 cm error that looks like bad SLAM.

**Offset and lever arm are entangled.** A marker 0.3 m behind the body at 1 m/s looks the same as a 0.3 s delay, so fitting the offset on position error alone gives a wrong offset and a flattering ATE. The script uses the speed profile to avoid that and warns when the two disagree. Never pick an offset by trying values until ATE is lowest.

evo's `--t_offset` is added to the estimate, not the reference. With `--sync_method interpolation` the `--t_max_diff` limit still applies, and its 0.01 s default rejects most matches at 10 Hz. Older evo versions have no interpolation option.

## Alignment

| Option | Removes | Use when |
|---|---|---|
| `--align` (Umeyama, all poses) | Rotation and translation | Default for ATE in different coordinate frames |
| `--n_to_align N` | The same, fitted on the first N poses | Showing how drift grows from the start |
| `--align_origin` | First pose difference | Both have correct orientation and the same body frame |
| `--correct_scale` | Scale too | Monocular vision only. With LiDAR it hides a real error |

Alignment on a nearly straight path leaves the roll about that line undetermined: do not interpret height or lateral error there.

## Position-only ground truth (one marker, one GNSS antenna, a surveying instrument)

- Only translation can be judged: `-r trans_part` for APE and `-r point_distance` for RPE. RPE with `trans_part` uses the reference orientation, so a file with placeholder orientation gives nonsense: in one test 11.5 m instead of the true 0.02 m.
- Measure the marker or antenna position in the body frame with a ruler or CAD. Alignment cannot remove a lever arm when the robot turns.
- Optical trackers can lose sight of the marker, and some sample irregularly. Do not interpolate the reference across a gap.
- The reference has its own latency too. For trackers that follow a target it can depend on speed. State it as an uncertainty.
- **Map projections are not exactly metric.** UTM, for example, is scaled by 0.9996 at its central meridian: 40 cm per km. For long runs correct for it, or work in a local east-north-up frame. Never mix ellipsoidal heights with heights above sea level: they can differ by tens of metres.

## Metrics

- **ATE/APE rmse:** global consistency. Grows with length and is dominated by early heading error, so it only compares runs on the same path.
- **RPE over distance** (`--delta 10 --delta_unit m --all_pairs`): local drift. The better number to compare odometry systems.
- **End-point error as a percentage of distance:** only fair if the path does not return to the start by design.

Report median and maximum next to rmse. One jump can dominate rmse.

## RTK as reference

Check the fix type for every sample before calling it ground truth. RTK fixed is centimetre level, float is decimetres and wanders, and standalone is metres. Filter on carrier solution status and reported accuracy, not on the presence of a message. `NavSatFix.status` in many drivers cannot separate fixed from float reliably, so use the receiver's own message (for u-blox, `NAV-PVT` `carrSoln`: 2 is fixed, 1 is float). Look for jumps at fixed/float changes. Correction age above a few seconds degrades the result, and a baseline above 10 to 20 km does too.

## Report

State: path length and duration, number of matched poses out of the total, alignment used, offset applied and how it was found, lever arm and whether it was measured or fitted, reference accuracy, and software commit and configuration. Show at least three runs, or say that it is one. Do not quote an error smaller than the reference's own accuracy.

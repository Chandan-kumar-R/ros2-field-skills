# Cameras, thermal, detection and calibration

Contents: images, thermal, detection nodes, LiDAR-camera calibration, evaluation.

## Images

- Publish `CameraInfo` with the same stamp and frame as the image. Without it nothing can be projected.
- Optical frames are x right, y down, z forward, while body frames are x forward, y left, z up. A missing `_optical_frame` rotation is a common reason why projected points land in the wrong place.
- Resizing or cropping an image changes the intrinsics. Scale `fx, fy, cx, cy` with it.
- Check whether the topic is raw or rectified before applying distortion. Applying it twice bends straight lines near the border.
- Rolling shutter and long exposure move features during motion. Test calibration and detection while driving, not only standing still.

## Thermal

- Keep the 16-bit image (`mono16`) for processing. The 8-bit version is contrast-stretched per frame, so the same temperature gets a different value in the next frame and a fixed threshold means nothing.
- Raw counts are not temperatures unless the camera outputs radiometric data. Say "intensity threshold" until it is calibrated.
- The shutter correction (FFC) freezes or shifts the image for a moment. Ignore frames during and just after it.
- Reflections and sunlit surfaces look like warm objects. Collect such false alarms on purpose and test with them.

## Detection nodes

- Keep the image stamp on the detections. Inference takes tens of milliseconds, and a detection placed with the current robot pose is wrong in turns.
- Process the newest image and drop the rest: queue depth 1. A growing queue shows up as detections that lag further and further.
- Match preprocessing with training: colour order (OpenCV gives BGR), resize method, normalisation. A wrong colour order lowers accuracy without an error.
- Time the stages separately (decode, preprocess, inference, postprocess, publish). Inference is often not the slowest.
- After export to TensorRT or a lower precision, evaluate accuracy again on the same images.

## LiDAR-camera calibration

1. Calibrate intrinsics first and fix them. Extrinsics cannot repair a bad lens model.
2. Synchronise, or keep everything still. An offset during motion ends up in the extrinsic.
3. **Cover the poses.** Plane-based methods need targets at clearly different orientations: with parallel planes, translation along the plane is not observable. Use at least three normals far from coplanar, at several distances and image regions, and more poses than the minimum.
4. Solve closed form (SVD) for a start value, then refine all poses together with a robust loss.
5. **Check on data not used in the fit.** Project LiDAR points on an image with thin vertical and horizontal edges, near and far. An error that is constant in pixels at every distance is rotation. One that shrinks with distance is translation.
6. Report the residual on held-out poses, and repeat with different subsets. If the result moves by more than the accuracy you need, collect better poses.

Write the result as a named transform with parent, child and direction (`camera_T_lidar` maps LiDAR points to the camera). Publish it as a static transform in one place only. Repeat the check after any mechanical change.

## Evaluating detection

- Split by recording, not by frame. Neighbouring frames are almost identical, so a random split leaks the test set into training.
- Report precision and recall at the threshold that runs on the robot, not only mAP. For safety uses, report missed events per event and false alarms per hour, by distance and lighting.
- Benchmark on the target computer in its final power mode, warmed up, with the other nodes running. Give p50 and p99 from image stamp to result.

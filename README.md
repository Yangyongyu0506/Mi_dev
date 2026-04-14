# Camera
To run camera, run the followings:
```bash
ros2 launch camera_test stereo_camera.py
ros2 lifecycle set mi_desktop_48_b0_2d_60_11_f3/camera/camera configure
ros2 lifecycle set mi_desktop_48_b0_2d_60_11_f3/camera/camera activate
ros2 lifecycle set stereo_camera configure
ros2 lifecycle set stereo_camera activate
```

# Cybercup Algorithms
This package provides a simple vision-based ball tracking pipeline with a finite-state controller and a service stub for kicking.

## trackball_cv_node
**Goal**: detect a colored ball in the RGB image and drive the robot to approach it, then trigger a kick.

Algorithm overview:
1. **Color segmentation**: convert the camera image to HSV and apply an `inRange` mask using `color_lower_hsv` and `color_upper_hsv`.
2. **Contour selection**: extract contours from the mask and select the largest contour by area.
3. **Target validation**: accept the detection only if the contour area exceeds `area_threshold`.
4. **Centroid estimation**: compute the contour center from image moments.
5. **Error computation**: compute horizontal and vertical pixel errors relative to the target proportions (`target_x`, `target_y`).
6. **PD control**: generate linear and angular velocities using proportional and derivative terms (`K_v`, `K_dv`, `K_w`, `K_dw`) with saturation (`max_v`, `max_w`).
7. **Finite-state machine**:
   - `SEARCHING`: rotate in place to reacquire the target when it is lost.
   - `APPROACHING`: drive toward the target using PD control.
   - `READY`: transition when the target is within error tolerances.
   - `KICKING`: apply a forward kick velocity for `kick_duration` then return to `SEARCHING`.
   - `IDLE`: stop after `search_timeout` expires without a target.

Key parameters:
- `color_lower_hsv`, `color_upper_hsv`: HSV threshold for the ball.
- `area_threshold`: minimum contour area to accept as a valid target.
- `target_x`, `target_y`: target position as image proportions.
- `error_x_tolerance`, `error_y_tolerance`: deadband in pixels for READY.
- `K_v`, `K_dv`, `K_w`, `K_dw`: PD gains.
- `max_v`, `max_w`: velocity limits.
- `search_timeout`: time before falling back to IDLE.
- `kick_v`, `kick_duration`: kicking behavior.

## kickball_server
**Goal**: provide a service entry point for kicking.

Algorithm overview:
- Exposes the `/<namespace>/kickball` service.
- Currently a stub that logs a service call and does not yet publish a kicking motion. It is intended to be wired to motion control later.

## Launch
Use `kick_demo.launch.py` to start both nodes:
```bash
ros2 launch cybercup kick_demo.launch.py
```

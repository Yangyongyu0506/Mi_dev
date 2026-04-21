# Camera
To run camera, run the followings:
```bash
ros2 launch camera_test stereo_camera.py
ros2 lifecycle set mi_desktop_48_b0_2d_60_11_f3/camera/camera configure
ros2 lifecycle set mi_desktop_48_b0_2d_60_11_f3/camera/camera activate
ros2 lifecycle set stereo_camera configure
ros2 lifecycle set stereo_camera activate
```
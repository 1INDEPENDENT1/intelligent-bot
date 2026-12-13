# Head-mounted color camera

Launch the camera on the stationary, actuated-head robot in WSL Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic. The headless server uses OGRE2 and EGL to render real scene images.

```bash
cd ~/robot_ws
source /opt/ros/jazzy/setup.bash
source scripts/ros_env.sh
colcon build --packages-up-to robot_camera --symlink-install
source install/setup.bash
ros2 launch robot_camera head_camera.launch.py gui:=false
```

Omit `gui:=false` to open Gazebo. The optional `world_file` is intended for self-contained fixtures with a world named `minimal`. The launch copies the world to a temporary directory, so use absolute resource paths for external assets. Source the same environment in another terminal for the commands below.

| ROS output | Interpretation |
| --- | --- |
| `/head/camera/image_raw` | 640 × 480 RGB8. The image stamp is simulation acquisition time. |
| `/head/camera/camera_info` | Pinhole calibration for the corresponding image. Join on equal simulation stamps. |
| `head_camera_optical_frame` | Fixed to `head_link`, 46 mm forward. Optical +Z is forward, +X is right and +Y is down. |

Subscribe to the two camera topics with volatile, best-effort sensor-data QoS. The configured 10 Hz rate uses simulation time. To inspect the calibration and pitch the camera up by 15 degrees:

```bash
ros2 topic echo --once --qos-reliability best_effort /head/camera/camera_info sensor_msgs/msg/CameraInfo
ros2 topic pub --once /head/pitch/target std_msgs/msg/Float64 '{data: 0.2617993877991494}'
ros2 topic echo --once /head/pitch/actual std_msgs/msg/Float64
```

A target of zero returns the head to neutral. The ordinary launch uses the existing floor world. The marker, fixed reference camera and native pose recorder belong to the test fixtures.

## Verification

Run `./scripts/check.sh` from the workspace for the fast tests and `./scripts/check.sh --full` for rendered behavior. The full suite checks fresh calibrated image pairs, marker position with the head level, movement on upward pitch and neutral return, and a fresh image when the marker is outside the view. The camera profile describes simulated optics. The stationary fixture verifies the simulated optics. [Acceptance procedure](../../specs/003-head-camera/quickstart.md)

## Combined motion test

The full gate also runs an isolated drive-equipped camera fixture. It checks a short right turn and left recovery, four quarter-turn crossings, upward and downward head pitch, and an approach to a fixed landmark. The combined case keeps the robot, observer and camera running across all maneuvers.

After building and sourcing the workspace, run the combined case alone with

```bash
PYTEST_ADDOPTS='-k test_combined' ctest --test-dir build/robot_camera --no-tests=error --output-on-failure -R '^test_motion_camera_gazebo$'
```

Each case writes a separate folder in `log/motion_camera_validation/`. Inspect `run.json` for checkpoint results, `pose.csv` and `images.csv` for native timing, `states.jsonl` for drive feedback and the named `.npy` files for captured RGB. The [validation guide](../../specs/004-motion-camera-test/quickstart.md) covers the independent tests and both gates.

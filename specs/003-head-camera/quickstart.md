# Head-camera validation guide

Run inside Ubuntu-24.04 WSL from the workspace. Prepare the existing workspace dependencies as documented in the [project README](../../README.md), including the drive message generators for a whole-workspace build. The host needs a functioning OGRE2 EGL renderer for server-side images.

## Build and observe

```bash
cd ~/robot_ws
source /opt/ros/jazzy/setup.bash
source scripts/ros_env.sh
colcon build --symlink-install
source install/setup.bash
ros2 launch robot_camera head_camera.launch.py gui:=false
```

Source the same environment in another terminal. Inspect the two endpoints and the mount, then command an upward pitch.

```bash
ros2 topic info -v /head/camera/image_raw
ros2 topic echo --once --qos-reliability best_effort /head/camera/camera_info sensor_msgs/msg/CameraInfo
"$(ros2 pkg prefix tf2_ros)/lib/tf2_ros/tf2_echo" head_link head_camera_optical_frame
```

Stop the continuous TF inspection with Ctrl+C before sending the command.

```bash
ros2 topic pub --once /head/pitch/target std_msgs/msg/Float64 '{data: 0.2617993877991494}'
ros2 topic echo --once /head/pitch/actual std_msgs/msg/Float64
```

Use these checks for discovery and inspection. The automated test associates images with measured settled poses. Stop the manual launch before starting the gates.

## Run qualification

```bash
./scripts/check.sh
./scripts/check.sh --full
colcon test-result --verbose
```

Fast tests cover optics, frame conventions, generated models, message validation, detector, raster bounds and capture association. The full gate launches the rendered fixtures on isolated ROS domains and Gazebo partitions. It must exercise both fixture scenes through the public camera topics and report individual outcomes.

| Case | Expected evidence |
| --- | --- |
| Camera ready | Two increasing simulation captures, matching calibration, decodable RGB and valid optical TF. |
| Neutral → +15° → neutral | Three fresh post-hold captures with independent native poses, both pixel coordinates inside their derived intervals, downward movement on pitch-up, and measured return within the two neutral bounds. |
| Marker outside view | Fresh scene image, valid metadata, verified empty projected footprint in the viewport and zero detected markers. |

Retain xUnit results plus the evaluated images, numerical records and renderer log under `log/head_camera_validation/<run>/`. On failure identify the phase and whether discovery, rendering, calibration, pose association, hold or pixel comparison failed. Review native and ROS timestamps before diagnosing a projection error. Preserve failed runs when retrying. Record any skipped or unavailable checks and obtain independent review before declaring the feature complete.

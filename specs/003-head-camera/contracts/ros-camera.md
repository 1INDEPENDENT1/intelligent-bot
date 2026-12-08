# Head-camera public interface

Start the camera-equipped actuated robot with `ros2 launch robot_camera head_camera.launch.py gui:=false`. This planned entry point starts one robot and one simulation clock. The default scene supports ordinary viewing. The automated test supplies a generated fixture world through the launch's world_file argument. GUI selects a window for manual observation. Headless selects server-side EGL rendering.

| ROS interface | Type | Contract |
| --- | --- | --- |
| /head/camera/image_raw | sensor_msgs/msg/Image | GZ_TO_ROS from gz.msgs.Image at the same name. Packed rgb8 color at 640 × 480, valid row stride and payload, simulation acquisition stamp, frame head_camera_optical_frame. |
| /head/camera/camera_info | sensor_msgs/msg/CameraInfo | GZ_TO_ROS from gz.msgs.CameraInfo at the same name. Same dimensions, capture stamp and optical frame as its image. Monocular pinhole, zero distortion, identity rectification, K with fx=fy=320/tan(π/6), cx=320, cy=240 and matching P with zero translation. Store focal values at double precision in the profile. |
| /tf_static | tf2_msgs/msg/TFMessage | Fixed head_link → head_camera_optical_frame transform. Translation (0.046,0,0) m, URDF roll/pitch/yaw (−π/2,0,−π/2). At zero head pitch optical +Z points forward, +X right, +Y down. |
| /head/pitch/target, /head/pitch/actual | std_msgs/msg/Float64 | Existing upward-positive radians, same validation, command and feedback semantics as the [head package](../../../src/robot_head/README.md). |

Use volatile best-effort sensor-data QoS for camera streams with compatible subscribers. Configure a one-way Gazebo-to-ROS bridge for each camera topic. Lost or unmatched messages cannot form a pair. Subscribe to both and join by acquisition stamp. A configured update rate of 10 Hz describes simulation scheduling and carries no wall-time delivery guarantee. Missing frames and calibration are observable through the absence of valid pairs. TF nodes and observers use simulation time.

Use the camera simulation configuration for mount and optics. Preserve existing entry points for the description, head-only and track-drive robots. Marker detection, test-only step traces and pass/fail reports are outside the public interface.

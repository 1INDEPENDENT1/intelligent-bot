# Combined fixture contract

The test uses existing interfaces on a private ROS domain and Gazebo partition. Control comes exclusively from public commands. Native observations provide independent measurement.

| Interface | Contract |
| --- | --- |
| `/head/pitch/target` | Publish std_msgs/msg/Float64 in radians, positive up. Wait for discovery. Approach from the leading edge of the acceptance band, command the exact pitch at the crossing and use native relative pitch for the settled view. |
| `/track_drive/command` | Publish reliable robot_drive/msg/TrackCommand with LEFT, RIGHT or FORWARD at 0.5 drive. Renew every 0.05 wall seconds under the existing 6 V profile with 0.25 simulated seconds of lifetime. End movement with STOP at zero. |
| `/track_drive/state` | Subscribe best effort to robot_drive/msg/TrackDriveState. Confirm fresh acceptance, matching direction, ACTIVE and valid feedback. At STOP require EXPLICIT_STOP, cleared deadline and zero motor torque. Trace the [drive acceptance chain](../data-model.md#drive-command-evidence) through renewals, reversal and STOP. Reject expiry, late acceptance or missing command history even when the latest state looks valid. |
| `/head/camera/image_raw` and `/head/camera/camera_info` | Subscribe with sensor-data QoS to sensor_msgs/msg/Image and CameraInfo. Use the existing 640 × 480 rgb8 validation and `head_link` to `head_camera_optical_frame` transform. |
| Test-only Gazebo evidence | Capture body and head poses on every unpaused step, and header sequence and time for each native image. Apply the [continuity and association rules](../data-model.md#samples) through transit, holds and coast. Measure chassis rest at each pitch view and signed clearance at every approach step. |

## Run and failure contract

Use one observer through the entire scenario. Keep state intake and command renewal active while waiting for evidence. Buffer required images before expensive analysis. For a short turn compare the view immediately before the maneuver with a fresh view at the end of its signed excursion. During recovery use a view from the right excursion and a later view as the robot crosses its starting heading. Allow a captured endpoint to serve as the next leg's baseline. Each comparison requires distinct acquisition times.

Register the rendered suite with the same CTest `TIMEOUT 0` property as `test_camera_gazebo` after ament registration. This disables the outer 60 s default for the four-case suite. Bound discovery, evidence collection, command transitions and rest checks inside each case. Use the camera fixture's 60 s wall budget per awaited checkpoint with a fixed deadline, including missing messages, motion shortfalls and incomplete holds. Honor the existing cancellation file. On success, timeout, interruption or failure, cease renewal, send STOP when connected and clean up owned processes using the camera fixture's bounded shutdown.

Write a unique directory under `log/motion_camera_validation/` per case. Retain generated model and scene, launch log, native pose and sequence traces, command and state history, selected RGB images, calibration and per-checkpoint JSON as defined in the [data model](../data-model.md). For each run include the capture span, empty periods and sequence gaps, any missing drive steps, acceptance counters, stamps and deadlines, pitch rest measurements and minimum clearance with its time where applicable. Name the first failing interval. Leave failed runs available. A case passes only after every required comparison and cleanup succeeds.

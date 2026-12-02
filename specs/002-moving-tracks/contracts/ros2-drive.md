# ROS 2 Track Drive Contract

## Interfaces

| Name | Type | Direction |
| --- | --- | --- |
| `/track_drive/command` | `robot_drive/msg/TrackCommand` | Operator or behavior publisher to drive controller |
| `/track_drive/state` | `robot_drive/msg/TrackDriveState` | Drive controller to operator and verification subscribers |

Commands use reliable, volatile ROS QoS with Keep Last depth 10. The controller processes requests in middleware take order at each control update. Within that update, the final accepted request determines the applied drive. Use a single active command publisher for ordinary driving. State uses best effort, volatile and Keep Last depth 10. The simulation emits a state sample on each completed unpaused step with a representable stamp. Use the in-process physics fixture for checks that require every step. ROS integration tests report gaps and check the state transitions they actually observe. [ROS Jazzy QoS definitions](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Concepts/Intermediate/About-Quality-of-Service-Settings.rst)

### TrackCommand

`uint8 direction` and `float64 drive`. The magnitude `d` must be finite and in [0, 1], inclusive. Explicit STOP takes zero magnitude. Zero magnitude with any valid movement direction also stops and is reported separately. An invalid direction or invalid magnitude changes only rejection bookkeeping.

| Direction | ID | Left signed drive | Right signed drive |
| --- | ---: | ---: | ---: |
| STOP | 0 | 0 | 0 |
| FORWARD | 1 | +d | +d |
| REVERSE | 2 | −d | −d |
| LEFT | 3 | −d | +d |
| RIGHT | 4 | +d | −d |

A message is stamped using the current control update’s simulation time when taken by the controller. Source-wall time and sender clock are irrelevant. First handle the requests taken on the update, then evaluate its deadline. With no accepted renewal on that update, a deadline equal to or earlier than the update time clears both efforts before physics. When paused, incoming messages can be taken at the frozen simulation time and no motion is integrated. A reset clears active and queued commands already present at the reset. Commands arriving after reset are new input. There is no default expiry selected for hardware.

### Clock and expiry range

Use nonnegative integer simulation nanoseconds. The wire limit is `M = 2_147_483_647_999_999_999 ns`, the greatest nonnegative `builtin_interfaces/Time`. Parse the configured duration as decimal seconds and require an exact whole-nanosecond value in `[1, M]`. At receipt time `t` in `[0, M]`, accept a nonzero movement only if `timeout_ns <= M - t`. Check before adding. A movement that fails this test is rejected with `DEADLINE_OUT_OF_RANGE` and leaves the previous command and deadline unchanged. At the exact maximum deadline the existing expiry rule applies. A stop request with a representable receipt time does not require deadline arithmetic.

If the simulation clock itself leaves `[0, M]`, clear active and queued input, remove both front efforts, and report a clock-range diagnostic. Suspend state publication and command acceptance while the stamp is unrepresentable. Resume in a fresh epoch after a reset or rewind to a representable stamp. Discard input queued during the unsupported epoch before accepting a new command.

### TrackDriveState

| Field | ROS type | Meaning |
| --- | --- | --- |
| `header` | `std_msgs/Header` | Post-step simulation stamp, frame `world` |
| `step`, `epoch` | `uint64` each | Physics step and reset epoch |
| `direction`, `state_reason`, `last_rejection` | `uint8` each | Active command and status codes |
| `accepted_count`, `rejected_count` | `uint64` each | Counts of processed valid and invalid messages in current epoch |
| `deadline_active` | `bool` | A movement command has a deadline |
| `accepted_at`, `expires_at` | `builtin_interfaces/Time` each | Last accepted stamp with count greater than zero, and active expiration when deadline_active is true |
| `requested_drive` | `float64[2]` | Signed normalized requests in left, right order |
| `front_feedback_ready` | `bool` | Both front shaft observations used before this step were available and finite |
| `front_speed_valid`, `rear_speed_valid` | `bool[2]` each | Post-step shaft speed presence and validity in left, right order |
| `chassis_state_valid` | `bool` | Post-step chassis pose and twist are both available and valid |
| `motor_speed_rad_s`, `motor_torque_nm` | `float64[4]` each | Order is left 1, left 2, right 1, right 2. Speed is actual post-step shaft velocity when the corresponding front speed flag is true. Torque is the modeled contribution applied during that step. |
| `rear_speed_rad_s` | `float64[2]` | Actual passive rear roller speeds in left, right order |
| `chassis_pose`, `chassis_twist` | `geometry_msgs/Pose`, `geometry_msgs/Twist` | Gazebo chassis world pose and world-frame linear/angular velocity |

State reason IDs are STARTUP=0, ACTIVE=1, EXPLICIT_STOP=2, ZERO_DRIVE=3, EXPIRED=4, RESET=5. Rejection IDs are NONE=0, INVALID_DIRECTION=1, INVALID_MAGNITUDE=2, DEADLINE_OUT_OF_RANGE=3. When both request fields are invalid, report INVALID_DIRECTION. Preserve the last rejection and cumulative rejected count until the next rejection or epoch reset, so a valid renewal in the same update does not erase evidence. STOP is the reported direction when no movement command is active.

If either pre-step front speed is missing or non-finite, set `front_feedback_ready` false and apply zero torque to both front shafts for that step. Keep validating requests and evaluating expiry. The next step with valid front feedback resumes drive only if a movement command is still active. Feedback restoration alone leaves a stopped or expired command inactive. Post-step validity flags describe the same step as the published state. Set invalid speeds to zero and invalid chassis state to zero translation and twist with identity orientation. Consumers ignore numeric values whose validity flag is false. Modeled applied effort and command state remain meaningful when measurement fields are unavailable.

The simulation launch takes required `motor_voltage_v:=3|6` and a required `command_timeout_s` in the range defined above. Invalid configuration fails before propulsion is enabled. `gui:=true|false` follows the current simulation launch convention. The 3 V and 6 V profiles govern simulation only. The command contract itself has no dependency on voltage or on motor count.

# Moving Tracks Validation Guide

Run these commands from the repository root in Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic. The project uses Cyclone DDS by default.

## Build and run

Use the [repository dependency setup](../../README.md#build-and-run). The drive package uses `ros-jazzy-rosidl-default-generators` to build its ROS messages.

```bash
source scripts/ros_env.sh
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch robot_drive drive.launch.py gui:=false motor_voltage_v:=6 command_timeout_s:=0.25
```

In an additional terminal, source `scripts/ros_env.sh`, `/opt/ros/jazzy/setup.bash`, and `install/setup.bash`. Run one command publisher at a time. The example uses a 20 Hz publisher and a 0.25 s expiry so the interval spans five publication periods. These values are for this reproduction example. The launch requires an explicit interval.

```bash
ros2 topic pub --rate 20 /track_drive/command robot_drive/msg/TrackCommand '{direction: 1, drive: 0.5}'
ros2 topic pub --once /track_drive/command robot_drive/msg/TrackCommand '{direction: 0, drive: 0.0}'
ros2 topic echo /track_drive/state --qos-reliability best_effort
```

Interrupt the first publisher before sending a one-shot STOP. To observe explicit stop before expiry reliably, use a single test client that sends STOP as its next message while the previous movement is still valid. To exercise expiry, interrupt the movement publisher and send nothing else. Use direction 2 for reverse, 3 for left and 4 for right. Repeat with `motor_voltage_v:=3` or use `gui:=true` to observe either profile in Gazebo. The head pitch joint stays passive in the drive launch. Use the [separate head launch](../../src/robot_head/README.md) to test its actuator. The drive model approximates each track with a powered front sprocket and a passive rear roller. Its behavior applies to those simulated contacts and motor profiles. The [command contract](contracts/ros2-drive.md) lists expected shaft signs and state fields.

## Automated scenarios

```bash
./scripts/check.sh
./scripts/check.sh --full
```

Tests capture physics observations independently of the command handler and use simulation time for assertions. Use isolated ROS domain IDs, Gazebo partitions, generated model paths and process groups for launch tests. Reuse the repository’s cancellation and cleanup convention. Wall-time budgets are for infrastructure failures. Missing samples in a contiguous physics-fixture assertion, an unexpected reset, or a failed fixture must fail the affected case with its trace. The best-effort ROS stream can have gaps. Record them by epoch and step, require a received sample for each tested ROS state transition or measurement comparison, and fail when a required observation is absent within the test budget. Use a matched epoch and step when comparing ROS samples directly with the physics trace. Only the contiguous physics fixture establishes first-step cutoff.

| Scenario | Procedure and pass condition |
| --- | --- |
| Forward, reverse and turns | For each profile and direction start from a settled pose, renew a supported command, then record both front shaft directions and chassis pose. Project XY displacement onto the initial heading for straight motion. Accumulate signed yaw from consecutive world orientations for turns. Required signs must exceed the reference observation uncertainty. |
| Reversal and speed selection | Reverse while moving in each order. Start the second displacement window after both measured shaft signs have changed. At matched load compare two positive settings below or at full drive. Use steady windows and require the speed comparison to exceed the reference observation uncertainty. |
| Stop, expiry and recovery | From idle verify zero effort. From motion explicitly stop and repeat with a valid zero-drive motion request. Verify first-step effort removal, then measured rest. Renew before expiry and verify the original expiry passes while the command remains active. Stop publishing and verify effort is zero at the first step at or after the new expiry. Verify a fresh movement command works after each stop path. Pause before expiry and confirm no time elapses. Reset while moving and check a new epoch starts unpowered. |
| Invalid requests | Send an unknown direction, NaN and infinities, values below zero or above one, and STOP with nonzero magnitude. Inject a receipt time and timeout that yield the exact ROS wire maximum, then one nanosecond above it. While idle verify a rejected request leaves drive inactive. While moving verify the rejected request preserves the accepted generation and deadline. Send one near expiry and verify that expiry still occurs. In a separate clock-input test cross the wire range and verify zero drive and suspended command acceptance until reset to a representable time. |
| Feedback interruption | While moving, make one front shaft observation unavailable or non-finite. Use the contiguous physics fixture to verify both effort outputs are zero on detection and expiry still advances. Confirm ROS validity flags and placeholders for unavailable measurements. Restore feedback before expiry in one run and after expiry in another. Check that the first resumes eligible drive and the second stays unpowered until a fresh valid command. |
| Motor bench | Use a free revolute shaft with known inertia, zero passive bench drag and one fixture-owned force writer. Apply modeled drive torque plus separately specified opposing load. At each voltage and in each direction test the zero, midpoint and rated opposing torque. Log actual velocity from the joint and both torque terms. Choose the single-motor bench inertia J and timestep h so h × k ≤ J, where k is the motor slope. This prevents explicit integration from stepping past equilibrium in the bench model. Test the whole-robot output ceiling separately with its actual contacts and check timestep convergence if it overshoots. The no-load and rated mean absolute speeds round to the corresponding catalog values at its whole-rpm reporting precision, and intermediate speed is strictly between them. Also check the analytic unit cases to floating-point roundoff. The whole-robot run checks the production two-motor force path. |
| Pairing and unequal resistance | Confirm matching speed within each pair, two modeled contributions to each front effort, and absent motor force commands on the rear joints. Observe the rear rollers turning through contact. For unequal resistance, fix the generated whole chassis to a test stand with its rollers clear of the ground, so contact constraints do not couple the two shafts. Run a symmetric reference, then introduce known passive viscous drag on only one front shaft. Run both loaded sides in separate trials. The loaded side slows in each trial by more than observation uncertainty and both retain the commanded sign within the represented load range. |

## Measurement evidence

- Record the world, geometry and contact values, selected motor profile, initial and applied load, timestep, command receipts and deadlines, and the sampled shaft, pose and effort data. Gather link and joint state directly from Gazebo in a physics-test observer. Compare with published state where both are available. Verify front efforts before physics consumes the command and verify independent motion after physics.
- Predeclare the observation window using one revolution at the lowest rated output in the reference table, 60/30 = 2 simulation seconds. It is a sampling interval. Use matching windows in controls and across comparisons. For the bench, require adjacent windows to agree within the table’s whole-rpm reporting quantum. Set the bench’s settling budget from the configured shaft inertia, motor slope, initial speed and catalog resolution, accounting for any startup time spent in the bounded-torque region. Archive the configuration used.
- Establish a stationary baseline with the same contact geometry, no drive, and a fresh initial pose. Measure the velocity and accumulated pose drift envelopes over matching windows, including a half-timestep control for numerical sensitivity. Include a floating-point representation floor. Record these values before judging movement or stop tests. Use the resulting stationary bounds for rest and use the controlled run’s timestep sensitivity for loaded speed comparisons. Confirm the neutral envelope distinguishes a parked robot from the powered control. A drifting fixture or a difference comparable to uncertainty cannot establish behavior.
- Keep stop effort assertions separate from coast observations. After zero propulsive effort, require a contiguous stationary window using the maximum XY position and yaw change from the start of the window and both front shaft speeds. Retain the physics-reported chassis velocities as diagnostics. Contact solver velocity jitter can remain visible after pose changes are below resolution. Use a reproducible per-case simulation horizon justified by the installed passive losses and neutral/active fixture controls. The horizon is a test budget. Report an unsettled trace as a failure.
- Run a negative control with front effort disabled while requests remain active. The expected-drive test must fail to observe chassis travel. Retain both this negative result and valid powered evidence.
- Reproduce the bench and whole-robot checks in the full gate. Retain xUnit, trace/log paths, unique case counts, failed or skipped cases, and the independent reviewer’s findings. Hardware measurements are a separate validation step.

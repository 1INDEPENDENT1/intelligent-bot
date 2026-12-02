# Track drive simulation

The drive package adds continuous differential steering to the companion robot.
Each side uses two simulated motors at the same front shaft speed, with their
torques summed at the driven sprocket. Passive rear rollers and the driven
front sprockets approximate each track's ground contact. The drive launch uses
the passive head model. Use the existing [head-control launch](../robot_head/README.md)
to test the head actuator.

## Build and launch

Run from the workspace root on Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic.
Install workspace dependencies with `rosdep` as described in the
[project README](../../README.md#build-and-run). The drive message build depends
on `ros-jazzy-rosidl-default-generators`.

```bash
source /opt/ros/jazzy/setup.bash
source scripts/ros_env.sh
colcon build --symlink-install
source install/setup.bash
ros2 launch robot_drive drive.launch.py gui:=false motor_voltage_v:=6 command_timeout_s:=0.25
```

Choose the 3 V profile with `motor_voltage_v:=3`. Both voltage and timeout are
required. Set `gui:=true` for the Gazebo client. The timeout is expressed in
simulation seconds and must convert exactly to a positive whole number of
nanoseconds within the ROS timestamp range.

## Command and observe

Source the same ROS, project middleware, and workspace setup in each new
terminal. In an observer terminal run:

```bash
ros2 topic echo /track_drive/state --qos-reliability best_effort
```

In another terminal, renew a forward command:

```bash
ros2 topic pub --rate 20 /track_drive/command robot_drive/msg/TrackCommand '{direction: 1, drive: 0.5}'
```

| Direction | ID | Drive |
| --- | ---: | --- |
| Stop | 0 | 0 |
| Forward | 1 | [0, 1] |
| Reverse | 2 | [0, 1] |
| Left | 3 | [0, 1] |
| Right | 4 | [0, 1] |

Each new valid movement request starts a new command lifetime. Zero drive or
STOP clears propulsion. End the publisher with Ctrl+C to observe expiry.
To test explicit STOP before expiry, send it as the next message from the same
publisher while the movement command is active:

```yaml
{direction: 0, drive: 0.0}
```

The state topic reports command disposition, measured shaft speeds, modeled
torque contributions and the chassis world pose and twist. Check measurement
validity flags before using reported values. If either front shaft observation
is unavailable, both front shafts receive zero torque while expiry continues.
The [ROS contract](../../specs/002-moving-tracks/contracts/ros2-drive.md) defines
the topics, command ordering, clock range and exact fields.

## Motor profiles

The simulation uses two catalog operating points for each voltage in the
150:1 reduction column. These values describe one output shaft per motor.

| Profile | No-load speed | Rated speed | Rated torque | Brief torque ceiling |
| --- | ---: | ---: | ---: | ---: |
| 3 V | 52 rpm | 30 rpm | 0.5 kgf·cm | 1.1 kgf·cm |
| 6 V | 105 rpm | 60 rpm | 1.0 kgf·cm | 2.2 kgf·cm |

The brief ceiling bounds the simulated motor torque. Hardware performance,
motor heating, stall current, real belt behavior and the physical motor coupling
remain unverified. See the [data model](../../specs/002-moving-tracks/data-model.md)
for the torque-speed calculation and configured contact geometry.

The front shafts include a provisional reflected inertia of 0.000043 kg·m²
per side. At the existing 1 ms physics step, the steepest paired torque–speed
slope gives an explicit-integration bound of about 0.0000426 kg·m².
The original roller inertia was about 0.0000117 kg·m². The additional
inertia belongs to the simulation configuration. The motor data provide
steady-state operating points and no measured drivetrain inertia.

## Verify

```bash
./scripts/check.sh
./scripts/check.sh --full
```

The fast suite covers the policy, motor calculation, ROS adapter and model
generation. The full check runs packages sequentially by default, with any explicit
Colcon executor setting taking precedence. The suite includes the isolated
Gazebo shaft bench, physical
chassis fixtures and the normal ROS launch. The
[validation guide](../../specs/002-moving-tracks/quickstart.md) describes the
conditions, observation requirements and expected results.

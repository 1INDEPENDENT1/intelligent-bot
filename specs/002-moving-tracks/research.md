# Moving Tracks Research

## Command and expiry

**Decision** — Use a typed ROS 2 command topic with a normalized drive magnitude and a separate state topic. Keep the latest accepted command and its expiry in one simulation-step state machine. A movement publisher renews the command. Stop and expiry remove both drive torques. Require a positive expiry interval and an explicit 3 V or 6 V simulation profile when launching.

**Rationale** — Renewal and stop match the user’s confirmed behavior. The command fields represent four discrete intents, can reject invalid directions, and avoid sending simulator-specific motor data to higher-level callers. A Gazebo system can take ROS messages and evaluate the command on the same physics tick. ROS 2 Jazzy supports defining and consuming messages within a single package. [Jazzy interface tutorial](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Tutorials/Beginner-Client-Libraries/Single-Package-Define-And-Use-Interface.rst)

**Alternatives considered** — A ROS action is useful for a maneuver that finishes at a goal. This command has no distance or angle result. A Twist command implies SI chassis velocities and would require a separate rule for normalized drive and discrete steering. A periodic service would give per-request replies at the cost of service traffic on each renewal.

## Track contact and effort

**Decision** — Generate a drive variant from the current URDF. Keep the existing track envelopes as visuals and their fixed frames as mount references. Replace their fixed collisions in the drive variant with four cylindrical contacts on continuous joints. Apply the sum of two modeled torques to each front joint. Leave the rear joints unpowered and configure positive passive rolling loss. Retain the baseline and head-only entry points.

**Rationale** — This yields physical chassis motion and shaft-load droop with modest model complexity. The source URDF supplies the initial geometry: front and rear centers at +0.065 and −0.065 m along X, respective side centers at +0.0675 and −0.0675 m along Y, and axle height 0.025 m. The collision envelope has a 0.025 m radius and 0.025 m width. These envelope values seed the effective roller contact geometry. The 0.021 m visual inset is decorative. Use +Y joint axes on both sides so positive shaft rotation is forward. Preserve each side’s 0.15 kg assembly mass and compute consistent positive inertias for the resulting bodies. The real sprocket pitch radius and motor coupling still require measurement.

**Alternatives considered** — Individual belt links can improve distributed contact at additional solver and modeling cost. The stock TrackController accepts a commanded surface speed, which would require a separate force-coupling mechanism to demonstrate load-dependent shaft speed. Direct joint velocity control would prescribe the measurement the motor tests need to observe. [Gazebo TrackController](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1TrackController.html) · [Gazebo joint effort](https://gazebosim.org/api/sim/8/jointforcecmdcomponent.html)

## Gearmotor behavior

**Decision** — Use a steady-state effort model at the gearbox output. Convert rpm to rad/s and kgf·cm to N·m once. Use both supplied full-drive points to determine a line relating signed shaft speed and propulsive torque. In the supported interval this represents the documented trend. Below the rated speed, extrapolate only as needed for simulation startup or reversal, and bound output by the column’s instantaneous allowable torque. Represent zero drive as zero motor torque. See the [equations and configuration](data-model.md).

**Rationale** — A no-load speed clamp alone cannot produce the observed drop under external torque. The two points uniquely determine an interpolation without guessing motor electrical constants. For identical motors coupled at one shaft, the torque contributions sum and all coupled motors share the physical shaft speed. The provisional low-speed extrapolation supports numerical simulation of startup and reversal. It supplies no calibrated stall, continuous-load, inertia, or transient rating.

**Alternatives considered** — A calibrated brushed motor model would need motor constants, gearbox efficiency and inertia, and load data absent from the attachments. A two-speed switch would introduce artificial discontinuities and could not show the intermediate-load trend.

## Simulation integration and measurement

**Decision** — Use a C++17 model system with Gazebo Harmonic configure, pre-update, post-update and reset hooks. Drive applies joint effort before physics and reads actual joint velocity and chassis state after physics. Read the canonical chassis link selected by Gazebo or a verified equivalent world pose. The baseline URDF conversion lumps the fixed chassis under `base_footprint`. Use a controlled one-axis Gazebo motor bench plus whole-robot level and asymmetric-resistance runs.

**Rationale** — Gazebo exposes the required joint and world state and lets tests control simulation steps. The current project already uses Jazzy, Gazebo, ROS bridges, isolated ROS/Gazebo tests and a fast/full test gate. Register the new tests in the same gate. Independently observe pose, shaft speeds and effort application in the physics fixtures so an echo of requested state cannot pass. [Gazebo system lifecycle](https://gazebosim.org/api/sim/8/createsystemplugins.html) · [Gazebo simulation fixture API](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1TestFixture.html)

**Alternatives considered** — A ROS process bridging individual force commands would add transport latency and clock alignment at every physics step. Pose integrated from commanded or wheel speed would conceal contact failures and slip. Manual GUI inspection remains available for diagnosis.

**Dependency evidence** — This workspace has the ROS Jazzy Gazebo vendor packages, Gazebo Sim 8 headers and CMake config, DART, `rclcpp`, `ament_cmake_gtest` and `ros_gz_sim`. The standard `rosidl_default_generators` CMake package is available in apt metadata and absent locally. Declare it as a build dependency and resolve it during implementation. [ROS Gazebo vendor packages](https://gazebosim.org/docs/harmonic/ros2_gz_vendor_pkgs/)

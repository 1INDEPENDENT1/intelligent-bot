# Implementation Plan: Head-mounted color camera

**Date** 2026-12-07 · **Feature** `003-head-camera` · **Git branch at planning** `002-moving-tracks` · [Specification](spec.md)

## Summary

Give the stationary actuated-head robot a rendered forward color view in Gazebo. Publish a calibrated ROS image pair and verify that the observed marker tracks the actual head angle on both pixel axes. The [research decisions](research.md), [observation and error model](data-model.md), [ROS interface](contracts/ros-camera.md) and [validation guide](quickstart.md) define the work for task generation.

## Technical Context

Ubuntu 24.04 WSL2, ROS 2 Jazzy, Cyclone DDS, Gazebo Harmonic. Use Python 3 for launch, model composition and pytest, ament_cmake for registration, and a small test-only Gazebo Sim 8 C++ PostUpdate system for the independent pose trace. Runtime dependencies include robot_head, robot_description, ros_gz_bridge, ros_gz_sim, robot_state_publisher, sensor_msgs and the Gazebo Sensors/OGRE2 rendering stack. Tests use rclpy, tf2_ros, NumPy and the existing sim/ament tooling. Store versioned optics and fixtures in source, run evidence under ignored log directories. Scope is one RGB camera, one robot and one consumer contract. No hardware throughput target applies.

## Constitution Check

| Principles | Before research | After design |
| --- | --- | --- |
| 1–4, simulation, hardware independence, shared interfaces and ownership | Exercise a simulated camera on the existing head. | Standard Image/CameraInfo and TF form the public interface. The camera package owns sensor composition. Existing packages own geometry and actuation. |
| 5–8, contract, increments, verification and frames | Define picture, pose and acceptance observations before coding. | Fixed SI mount, optical axes, capture stamps and independently measured projection cover AC-01 through AC-05. A level view can ship as the first testable increment. |
| 9–12, configuration, safety, simplicity and specification | Reuse head limits and middleware conventions. | One optical profile and the existing actuator. No physical commands, tracking behavior, or new public messages. The marker is test equipment. |
| 13, completion | Require reproducible launch and behavioral evidence. | Fast/full gates, retained rendered observations and independent review are implementation exit criteria. |

Both planning checks pass. No constitutional exception is required.

## Project Structure

- `src/robot_camera/` (new) owns the camera profile, launch composition, native sensor and optical-frame additions, bridge configuration, user README and tests. Generate a temporary model from the installed baseline using robot_head's existing actuator generator, then add the sensor directly to head_link and a massless fixed optical frame for TF. Give the same generated URDF to the head launch, state publisher and spawner. Check the converted SDF for preserved head dynamics and sensor pose. Release temporary files on failure and shutdown.
- `src/robot_description/launch/gazebo.launch.py` and `src/robot_head/launch/head_control.launch.py` pass an optional world file and headless rendering setting through their existing include chain. Keep existing defaults. Derive camera world from the installed minimal world; retain its name, physics and spawn assumptions. Add the Sensors system once. Run the server with OGRE2 and EGL when gui is false for the camera.
- `src/robot_camera/test/` owns fixtures, a test-only stamped pose recorder, analytical projection and rendered launch scenarios. Use the existing process isolation and cleanup patterns. Keep inspection code and data outside normal camera launch.
- `scripts/check.sh` registers and checks camera suites and the gazebo label. Root and package READMEs will document launch, stream consumption and limitations. Feature documents reside beside this plan.

## Implementation sequence and verification

1. Build the camera-equipped model and camera world. Test rotation basis vectors, intrinsics, generated URDF/SDF, package installation and absence of duplicate actuators or bridges. Keep the existing three launches working.
2. Launch headlessly and prove publication through the public ROS topics. Allow for discovery. Verify multiple distinct pairs, dimensions, stride, frame, calibration and static TF. Record renderer failures explicitly.
3. Build the marker and step recorder. Unit-test detector, projection, bounds, stale frames and joins. Include deliberately wrong pitch sign, flipped optical axis, mismatched stamps, clipped/ambiguous targets and frozen image evidence. Check sampling assumptions using an independently positioned fixture before freezing qualification inputs.
4. Run the rendered neutral/up/neutral sequence and out-of-view case with the real head node. Attach complete positive and negative evidence. Validate default and headless launch paths as documented, preserve existing gates and request independent implementation review.

| Criterion | Requirement and outcome | Lowest sufficient evidence |
| --- | --- | --- |
| AC-01 | FR-001/FR-002, SC-001 | Unit-test metadata checks, exercise ROS pair and TF joins, then acquire at least two fresh pairs through the real headless launch. |
| AC-02 | FR-001/FR-002/FR-003/FR-004, SC-002 | Render neutral fixture and compare measured marker position and footprint with the independent projection. |
| AC-03 | FR-002/FR-003/FR-004, SC-002 | Render after measured upward hold. Verify both pixel intervals, disjoint rows and positive downward displacement. |
| AC-04 | FR-002/FR-003/FR-004, SC-002 | Render after return hold. Verify both per-pose intervals and the two-capture return interval. |
| AC-05 | FR-004, SC-003 | In a separate out-of-view fixture, acquire a fresh valid pair, independently establish geometric exclusion, then require zero marker detections. |

Both project gates must pass with registered behavioral cases. A missing renderer, lost pose trace, or an incomplete phase is a failed or unavailable check and must be reported. No physical-camera behavior is covered.

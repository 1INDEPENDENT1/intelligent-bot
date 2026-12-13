# Implementation Plan: Head, tracks and camera in one simulated run

**Branch** `004-motion-camera-test` | **Date** 2026-12-13 | [Specification](spec.md)

## Summary

Exercise the existing controls and public camera on one simulated robot. Check pixels against the measured world poses of the body and head. Run the turn, pitch and approach checks individually, then reuse the maneuvers in one uninterrupted acceptance case.

## Technical Context

- Ubuntu 24.04 WSL, ROS 2 Jazzy, Gazebo Harmonic with OGRE2 EGL, Python 3.12, NumPy, rclpy, pytest, ament CMake and C++17 for the native test recorder.
- Use installed robot_description, robot_head, robot_camera and robot_drive resources and ros_gz_bridge. Use Gazebo Sim 8, Transport 13 and Messages 10 for test observations.
- Keep one 1 ms physics timeline and the existing 10 Hz camera. Stream traces to a per-run directory and retain selected images. Respect existing bounded waits, command expiry, cancellation and cleanup. Apply the [contract](contracts/observations.md) for native camera continuity, drive acceptance history and bounded waits. Set CTest `TIMEOUT 0` on the rendered suite after registration, matching the existing camera suite. Keep the 60 s wall limit per checkpoint and bounded teardown.
- No hardware, public interface change or navigation controller is required.

## Constitution Check

**Before research.** Simulation-first testing is possible through existing commands and measurable outputs. Limit the change to test composition and qualification. Preserve explicit control ownership, configurable fixture inputs and existing subsystem tests.

**After design.** The [research](research.md) and [data model](data-model.md) define inputs, coordinates, units, comparison bounds and failure handling. Native probes are read-only and confined to the fixture. The three independent cases provide incremental verification. The combined case, regression gates, retained evidence and independent review are completion requirements. No exception is needed.

## Project Structure

### Documentation

This directory contains the specification, plan, research, data model, observation contract, [validation guide](quickstart.md) and task list. Record actual qualification in `verification.md` during implementation.

### Source code

Keep the suite beside the existing camera acceptance fixtures to share rendering, calibration and exact pose association. Add robot_drive only as a test dependency. Use `src/robot_camera/test/` for the following files.

| File | Responsibility |
| --- | --- |
| `motion_scene.py` | Generate the combined model, world and surveyed fixture. |
| `conftest.py` | Reuse process isolation and launch the combined model via the head launch plus camera bridge. |
| `camera_pose_recorder.cpp` | Keep the existing pose trace and optionally record native image sequence metadata in a separate trace. |
| `camera_geometry.py`, `motion_geometry.py` | Share projection and raster math, recognize four IDs and bound image measurements. |
| `motion_checks.py` | Pure decisions for camera continuity, command coverage, crossings, pitch, approach, signed clearance and rest. |
| `motion_run.py` | Reuse camera_observer.py, collect evidence, command each leg and report results. |
| `test_motion_camera.py`, `test_motion_camera_gazebo.py` | Fast synthetic checks and the four rendered acceptance cases. |

Register the suites in `src/robot_camera/CMakeLists.txt` and `scripts/check.sh`. Test-only Gazebo dependencies belong in `src/robot_camera/package.xml`.

## Verification by acceptance criterion

| Scope | Lowest-cost checks | Required system evidence |
| --- | --- | --- |
| AC-01, AC-02 · FR-001, FR-003 · SC-001 | Survey and model inspection, synthetic RGB masks, yaw wrap and crossing boundaries, gap and wrong-sign rejection, on-time and late reversals | Drive acceptance history, start A, four signed crossings with consecutive images or exact hits, and opposite horizontal shifts |
| AC-03, AC-04 · FR-004 · SC-002 | Synthetic projection, hold interruption, moving chassis, row ordering and residual neutral displacement | Four settled views of A with a measured rest window ending at each capture |
| AC-05 · FR-005 · SC-003 | Span uncertainty, signed displacement, coast and positive, zero and negative clearance | Two full views of A with increased height, reduced range and positive minimum clearance through final rest |
| AC-06 · FR-002, FR-006 · SC-003 | Mid-run capture stalls, missing renewals, independent deadlines, rewind and verdict tests | Same robot and epoch, continuous native captures and drive deadline coverage across transitions, repeated from a fresh start |

Exercise ROS discovery, state, calibration and control integration during the rendered tests. Compare reported results with actual collected cases. Resolve failures and obtain independent review before closing the feature.

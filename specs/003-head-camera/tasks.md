# Tasks: Head-mounted color camera

**Inputs** — [specification](spec.md), [plan](plan.md), [research](research.md), [data model](data-model.md), [ROS contract](contracts/ros-camera.md) and [validation guide](quickstart.md).

## Phase 1 — Setup

- [X] T001 Create the camera package manifest and build skeleton in `src/robot_camera/package.xml` and `src/robot_camera/CMakeLists.txt`. Declare the planned runtime and test dependencies, install the Python module and launch/config resources as they are added, and verify that colcon discovers the package.

## Phase 2 — Shared launch and test foundations

- [X] T002 Add regression cases in `src/robot_camera/test/test_camera_model.py` for the default baseline world, optional world override and camera-specific headless rendering arguments. Register the suite in `src/robot_camera/CMakeLists.txt` and demonstrate the missing override on the existing launch path.
- [X] T003 Extend `src/robot_description/launch/gazebo.launch.py` and `src/robot_head/launch/head_control.launch.py` to forward the optional world and rendering arguments. Preserve the existing default world, spawn name, GUI behavior and preconfigured model path. Run T002.
- [X] T004 Build the isolated ROS/Gazebo test fixture in `src/robot_camera/test/conftest.py`. Reuse the project's domain and partition isolation, bounded discovery and head-test cleanup patterns. Give each run its own evidence directory and retain renderer output after failures.

## Phase 3 — US1: See what the robot faces (P1, MVP)

**Independent check.** Launch one camera-equipped robot headlessly. Receive two advancing calibrated RGB frames, resolve the optical mount and locate the level marker within its predicted row and column intervals.

- [X] T005 [P] [US1] Extend `src/robot_camera/test/test_camera_model.py` to check the installed profile, optical basis, sensor attachment after URDF-to-SDF conversion, original head inertia/limits, one actuator, and one Sensors system in the generated world.
- [X] T006 [P] [US1] Write message and association tests in `src/robot_camera/test/test_camera_interfaces.py`. Exercise both arrival orders, distinct advancing stamps, malformed payloads, conflicting frames, missing calibration, stale samples, missing poses and clock rewind. Include a ROS publisher/subscriber case using the contract QoS.
- [X] T007 [P] [US1] Write known-answer tests in `src/robot_camera/test/test_camera_geometry.py` for optical handedness, four-corner projection, half-pixel conversion, clipped and ambiguous markers, and inner/outer raster bounds on each axis. Include errors that swap axes or detect a different red component.
- [X] T008 [P] [US1] Specify AC-01 and AC-02 as separate headless launch cases in `src/robot_camera/test/test_camera_gazebo.py`. Use the real public streams for color, calibration and TF. Require exact-step native pose evidence and independent marker predictions for AC-02.
- [X] T009 [US1] Register T006–T008 in `src/robot_camera/CMakeLists.txt`, label only the rendered suite gazebo, and run the focused tests before implementing the camera. Capture the expected failures and distinguish missing capability from test setup errors.
- [X] T010 [US1] Define one simulation profile in `src/robot_camera/config/camera.yaml` and generate the model/world in `src/robot_camera/robot_camera/simulation_model.py`. Reuse the head actuator generator. Place the sensor 0.046 m forward on head_link with the contract optical transform. Apply the specified 640 × 480 optics, 60° horizontal FOV, 10 Hz, clip planes and explicit intrinsics. Derive the world from minimal.sdf with one OGRE2 Sensors system.
- [X] T011 [US1] Configure both one-way GZ_TO_ROS streams in `src/robot_camera/config/bridge.yaml`. Compose the installed head launch, model, world and bridge in `src/robot_camera/launch/head_camera.launch.py`. Use the same model for TF and spawning, one robot/clock, server-side EGL for gui:=false, and clean temporary resources on shutdown or failure.
- [X] T012 [US1] Implement the test observer in `src/robot_camera/test/camera_observer.py`. “Join image and information on equal stamps in the same run in either arrival order.” Validate packed rgb8 data, size/stride, finite matching calibration, capture-time TF and fixed mount. “Count only distinct advancing captures.” Clear pending evidence on rewind and fail bounded waits with the missing observation identified.
- [X] T013 [US1] Implement and build the test-only recorder in `src/robot_camera/test/camera_pose_recorder.cpp` and `src/robot_camera/CMakeLists.txt`. Record run identity, iteration, sim nanoseconds, world poses for chassis and head after fixed-joint reduction, and actual upward-positive pitch on each unpaused PostUpdate. Match poses to captures by exact epoch and stamp. “Reject a missing, duplicated ambiguous or cross-epoch step.”
- [X] T014 [US1] Construct the neutral test scene in `src/robot_camera/test/camera_scene.py`. Place the flat 80 mm emissive red face at the surveyed coordinates from research.md with neutral lighting and background. Load the recorder only in test worlds. Keep the known marker geometry and specified mount used for prediction independent of observed pixels and reported camera TF.
- [X] T015 [US1] Implement full-frame red detection and independent projection in `src/robot_camera/test/camera_geometry.py`. Use measured native pose and validated calibration. Apply “require nonempty I and I ⊆ M ⊆ O” and the axis midpoint formula in data-model.md. Reject ambiguous masks and clipped positive fixtures. Run T007.
- [X] T016 [US1] Validate the grid convention, color separation and footprint bounds with a separate known-pose render in `src/robot_camera/test/test_camera_gazebo.py`. Freeze optics, fixture, detector and bounds before collecting acceptance evidence. Diagnose discrepancies against the documented premises.
- [X] T017 [US1] Run T005–T008 with the installed camera package. For neutral capture require the existing three-second ±2° measured hold, a strictly later in-band frame, and the matching native step. Retain the AC-01 and AC-02 images, stamps, calibration, poses, measured/predicted centers, bounds and outcomes under `log/head_camera_validation/`.

## Phase 4 — US2: Aim the camera with the head (P2)

**Independent check.** Start a fresh robot and run neutral → +15° → neutral. Check both image coordinates after each measured hold. In a separate out-of-view scene require a fresh valid frame with zero markers. Neither test reads US1's saved evidence.

- [X] T018 [P] [US2] Add negative controls and phase-selection tests in `src/robot_camera/test/test_camera_interfaces.py`. Reject pre-hold captures delivered late, broken native hold continuity, cross-epoch joins and captures acquired after the head leaves its band.
- [X] T019 [P] [US2] Extend `src/robot_camera/test/test_camera_geometry.py` with two-capture return intervals on both axes, disjoint upward/neutral row intervals, a frozen-image sequence, and an entirely offscreen polygon with and without a fresh image.
- [X] T020 [US2] Add rendered scenarios for AC-03/04 and AC-05 to `src/robot_camera/test/test_camera_gazebo.py`. Record a result for each criterion and run the new focused tests before completing their observer and fixture support.
- [X] T021 [US2] Extend `src/robot_camera/test/camera_observer.py` to drive the existing head target through 0, +π/12, 0. Establish a fresh hold for each phase from consecutive native steps. “Select the first eligible matched capture strictly later than hold completion while still in band.” Preserve evidence for each completed phase on failure.
- [X] T022 [US2] Complete cross-pose checks in `src/robot_camera/test/camera_geometry.py`. Require downward observed displacement on upward pitch and evaluate the neutral-return difference interval per axis from the two measured-pose projections. Run the synthetic frozen, flipped and residual-pitch cases.
- [X] T023 [US2] Add the separate negative world in `src/robot_camera/test/camera_scene.py` with the marker centered at y = −2 m. Confirm geometric exclusion at capture, valid RGB/calibration/pose and an empty detected mask. Report missing frames separately from a successful empty detection.
- [X] T024 [US2] Run the motion and out-of-view cases independently through the installed launch. Retain images and per-criterion evidence under `log/head_camera_validation/`. Cross-check T018–T023 and rerun the level-view case for regression.

## Phase 5 — Project qualification

- [X] T025 Verify camera suite registration and fast/full selection in `scripts/check.sh`. Confirm that fast runs model, geometry and ROS checks, full includes the rendered cases, and missing registrations fail the gate.
- [X] T026 Document launch, topics, frame conventions and simulation limitations in `src/robot_camera/README.md` and `README.md`. Exercise the installed default and headless launch paths and the commands in `specs/003-head-camera/quickstart.md`. Verify ordinary launch excludes test instrumentation and existing baseline, head and drive entry points still work.
- [X] T027 Run `./scripts/check.sh` and `./scripts/check.sh --full`; inspect individual registered cases and retain xUnit, evaluated frames, numerical records and renderer logs. Record actual outcomes, retries, failed/skipped cases and hardware scope in `specs/003-head-camera/verification.md`.
- [X] T028 Request independent review from the reviewer subagent against `specs/003-head-camera/spec.md` and `specs/003-head-camera/verification.md`. Resolve blocking findings, rerun affected checks and record the disposition and remaining limitations in the verification record and `memory.md`.

## Dependencies and delivery

Setup → shared launch/test foundations → US1 level-view MVP → US2 aiming and negative scene → project qualification. US2 reuses the camera, recorder and projection checks delivered by US1. Its acceptance run starts from a clean simulation. Keep AC-05 separately executable so a motion-test failure cannot mask its outcome.

**Parallel examples.** After T004, T005–T008 can be authored in distinct files before T009 registers them. After T017, T018 and T019 can be authored independently before T020. Run simulator-backed verification in isolation following the project scheduling policy.

| Acceptance scenario | Requirements | Success criterion | Implementation evidence |
| --- | --- | --- | --- |
| AC-01, advancing calibrated images | FR-001, FR-002 | SC-001 | T006, T008, T011–T013, T017 |
| AC-02, level marker | FR-001, FR-002, FR-003, FR-004 | SC-002, neutral phase | T005, T007–T008, T013–T017 |
| AC-03, upward pitch | FR-002, FR-003, FR-004 | SC-002, upward phase | T018–T022, T024 |
| AC-04, neutral return | FR-002, FR-003, FR-004 | SC-002, return phase | T018–T022, T024 |
| AC-05, marker outside view | FR-004 | SC-003 | T019–T020, T023–T024 |

---
description: "Implementation and verification tasks for Moving Tracks"
---

# Tasks — Moving Tracks

**Input** — [Specification](spec.md), [plan](plan.md), [research](research.md), [data model](data-model.md), [ROS 2 contract](contracts/ros2-drive.md), and [validation guide](quickstart.md).

**Tests** — The specification requires automated tests. Write each behavior test before its implementation, record an expected failure for the missing behavior, then run it again after implementation. Run the project gates and independent review before closing the feature.

## Format

Each task has a checkbox, a sequential ID, an optional [P] for work that can proceed alongside another marked task with separate files after its prerequisites, and a story tag for story phases. Paths start at the repository root.

## Phase 1 — Setup

- [X] T001 Confirm the ROS 2 Jazzy and Gazebo Harmonic development tools and resolve the declared dependencies for `src/robot_drive/package.xml`, including `rosidl_default_generators`, Gazebo Sim/Plugin vendor packages, `rclcpp`, and the test dependencies. Use the repository environment in `scripts/ros_env.sh` and record missing prerequisites.
- [X] T002 Create the C++17 ament package with buildable core-library scaffolding, install rules and test support in `src/robot_drive/CMakeLists.txt` and `src/robot_drive/package.xml`. Install the separate Python model module using `src/robot_drive/robot_drive_model/__init__.py`, keeping its import name distinct from generated `robot_drive.msg`.
- [X] T003 Define and generate the typed command and state interfaces from the [ROS 2 contract](contracts/ros2-drive.md) in `src/robot_drive/msg/TrackCommand.msg`, `src/robot_drive/msg/TrackDriveState.msg`, and `src/robot_drive/CMakeLists.txt`. Preserve the exact numeric codes, field types, fixed array lengths, feedback validity fields and motor ordering.

## Phase 2 — Shared foundations

- [X] T004 [P] Write and register `test_drive_core` in `src/robot_drive/test/test_drive_core.cpp` and `src/robot_drive/CMakeLists.txt` before implementing the policy and motor model. Cover direction, finite drive in [0, 1], stop and expiry, pause and reset clock inputs, both profiles and signs, rated and intermediate loads, and bounded torque. Include the exact ROS maximum deadline, one nanosecond above it, and rejection without renewal. Add only the interface and build scaffolding needed to run the cases. Build `robot_drive`, then run `ctest --test-dir build/robot_drive -R '^test_drive_core$' --no-tests=error --output-on-failure` and record behavior failures (AC-04–AC-08).
- [X] T005 [P] Write model generation tests in `src/robot_drive/test/test_drive_model.py` for validated geometry/profile/timeout, loss and inertia inputs, preservation of mount frames and assembly mass, replacement of fixed collisions, positive-Y joint axes, passive rears and converted canonical chassis resolution. Use the source model in `src/robot_description/urdf/robot.urdf` (AC-09).
- [X] T006 [P] Implement `DrivePolicy` in `src/robot_drive/include/robot_drive/drive_policy.hpp` and `src/robot_drive/src/drive_policy.cpp`. Apply direction IDs and signed pairs from the contract. Enforce "Explicit STOP takes zero magnitude", integer nanoseconds with checked deadline arithmetic and DEADLINE_OUT_OF_RANGE rejection, absent deadline and zero requests when idle, renewal and expiry at the first due update, no renewal on rejection, separate acceptance and rejection bookkeeping, and unpowered startup and reset. Verify the policy cases in `src/robot_drive/test/test_drive_core.cpp`.
- [X] T007 [P] Implement the two validated 150:1 profiles and `motor_torque(profile, signed_drive, shaft_rad_s)` in `src/robot_drive/include/robot_drive/motor_model.hpp` and `src/robot_drive/src/motor_model.cpp`. Enforce "positive rated and no-load speeds with rated speed below no-load speed, and positive rated torque below the brief allowable ceiling". Use 52/30 rpm with 0.5/1.1 kgf·cm at 3 V and 105/60 rpm with 1.0/2.2 kgf·cm at 6 V, with the rated/brief torques listed in that order. Convert once to SI, apply the model equation in both directions and verify the core motor cases in `src/robot_drive/test/test_drive_core.cpp`.
- [X] T008 [P] Generate the configurable drive URDF variant in `src/robot_drive/robot_drive_model/model.py` and define source-derived geometry, positive inertias and passive losses in `src/robot_drive/config/drive_model.yaml`. Keep the fixed visual mount frames, replace their contact with four cylindrical rolling contacts, retain 0.15 kg per side, and include all four roller joints alongside the head in the drive variant's joint state publisher. Validate both the generated model and baseline conversion with `src/robot_drive/test/test_drive_model.py`.
- [X] T009 Run the now-implemented core suite. Register the model and Gazebo suites and prepare the step-controlled observer in `src/robot_drive/test/test_drive_gazebo.cpp` and `src/robot_drive/CMakeLists.txt`. Record independent canonical world pose and twist, front/rear shaft speeds and front effort after the drive writer and before physics consumes it. Use consecutive authoritative physics observations for first-step assertions. Apply the [fixture procedures](quickstart.md#measurement-evidence) for finite contiguous samples, isolated runs, two-second windows, stationary control and timestep sensitivity. Fail the affected case on missing data, an unexpected reset, or an unusable fixture.
- [X] T010 [P] Define the gravity-neutral, zero-drag one-axis world with known inertia in `src/robot_drive/test/worlds/motor_bench.sdf`. Choose its timestep and inertia to satisfy the validation guide's `h × k ≤ J` bound.
- [X] T011 [P] Add the motor-bench cases to `src/robot_drive/test/test_drive_gazebo.cpp` before wiring the load fixture. Test both profiles and directions, both catalog points at whole-rpm precision, intermediate-load ordering and the no-load ceiling while propelling (AC-08, SC-003).
- [X] T012 Wire the bench-owned force writer in `src/robot_drive/test/test_drive_gazebo.cpp` using the production motor function and a separately recorded opposing load. Run the shaft bench before contact qualification and retain its rpm, load and torque evidence under `log/track_drive_validation/` (AC-08).

**Checkpoint** — Policy and model cases pass. The Gazebo observer can independently sample the generated robot before drive commands are connected. The standalone motor bench reproduces the reference points before contact qualification.

## Phase 3 — User Story 1 · Drive and steer (P1)

**Goal** — Forward/reverse and left/right commands move the simulated robot in the expected direction at selectable drive settings.

**Independent test** — From a settled pose, issue each command under 3 V and 6 V and compare measured shaft signs and world displacement or yaw. Reverse motion in both orders and compare actual steady shaft speeds at two positive settings under matched load.

### Tests

- [X] T013 [P] [US1] Add typed ROS integration tests in `src/robot_drive/test/test_drive_ros.cpp` for all direction IDs, magnitudes 0 and 1, same-update middleware take order, the final accepted request, and the agreed command/state QoS and fields, including validity flags and placeholders. For ROS state, report observed gaps and require a matching sample for each asserted transition instead of requiring receipt on every step. Verify the adapter with an injected simulation receipt stamp (AC-01–AC-05, FR-007).
- [X] T014 [P] [US1] Add Gazebo tests in `src/robot_drive/test/test_drive_gazebo.cpp` for forward/reverse displacement projected onto initial heading, signed left/right yaw with opposite shaft directions, both reversal sequences and post-reversal travel, and steady speed ordering under matched load. Run all four maneuvers for both voltages. Add a front-effort-disabled negative control with active requests to prove simulated motion is measured (AC-01–AC-04, SC-001, SC-004).
- [X] T015 [P] [US1] Add a headless ROS launch smoke test in `src/robot_drive/test/test_drive_launch.py` that runs the normal entry point, publishes a valid movement then stop, and observes shaft motion, chassis motion and zero effort. Test rejection of invalid launch arguments, including a timeout above the supported range, and reuse the repository's isolated domain, Gazebo partition, child-process cleanup and cancellation conventions (AC-01, AC-05, FR-007).

### Implementation

- [X] T016 [US1] Implement the ROS adapter in `src/robot_drive/include/robot_drive/drive_ros.hpp` and `src/robot_drive/src/drive_ros.cpp` with the two topic types, reliable command and best-effort state with volatile Keep Last depth 10, step-stamped intake and serialization of observed state. Preserve the final accepted request within one update. Run T013.
- [X] T017 [US1] Implement and register the Gazebo system in `src/robot_drive/src/drive_system.cpp` and `src/robot_drive/CMakeLists.txt`. Evaluate commands and deadlines on the simulator step. Apply each side's two signed motor torques once to its front shaft, leave the rear shafts passive, gate both efforts on valid front observations, and publish post-step shaft and world-frame chassis state with validity flags, step/epoch, reason and applied contributions. Keep validating movement and evaluating expiry during feedback loss.
- [X] T018 [US1] Implement and install the headless/GUI entry point in `src/robot_drive/launch/drive.launch.py` and `src/robot_drive/CMakeLists.txt`. Require `motor_voltage_v:=3|6` and the contract's exact whole-nanosecond `command_timeout_s` range `[1, M]` after decimal conversion. Use a generated model, expose the installed plugin and pass `model_file` to `src/robot_description/launch/gazebo.launch.py`.
- [X] T019 [US1] Run `src/robot_drive/test/test_drive_ros.cpp`, `src/robot_drive/test/test_drive_gazebo.cpp` and `src/robot_drive/test/test_drive_launch.py` for this story. Validate straight and skid-turn contact behavior, record signed trajectories and motor observations, and retain positive and disabled-effort evidence under `log/track_drive_validation/`.

**Checkpoint** — The simulation performs all four maneuvers with measurable motion, both reversal sequences and ordered speed settings. Basic stop and command expiry from the shared policy are active.

## Phase 4 — User Story 2 · Start, stop, and recover (P1)

**Goal** — Zero drive at startup. Active motion can be stopped or allowed to expire. Rejected requests leave the current renewal deadline intact.

**Independent test** — Use one repeatable forward command to exercise renewal past the old deadline, explicit and zero-drive stop, invalid input near expiry, exact first eligible effort cutoff, measured coast to rest, and valid recovery.

### Tests

- [X] T020 [P] [US2] Extend `src/robot_drive/test/test_drive_ros.cpp` with rejected direction and invalid magnitude cases including NaN, both infinities, values outside [0, 1] and STOP with nonzero drive. Cover receipt in the same update as a valid command and around the exact expiry boundary, with stable accepted count/deadline on rejection, correct reason IDs successful recovery, and exact wire-range deadline acceptance/rejection without modifying the last valid deadline (AC-05–AC-07, FR-005, FR-006).
- [X] T021 [P] [US2] Extend `src/robot_drive/test/test_drive_gazebo.cpp` to prove zero startup effort, first-update cutoff for STOP and zero-drive, renewal across the old deadline, first update at or after the renewed deadline, recovery, paused clock and reset while moving. Check that the previous epoch's queued input cannot reactivate it. Inject missing and non-finite front feedback while active, prove zero effort and continued expiry, and verify recovery before versus after expiry. Check front, rear and chassis measurement validity and placeholders. Exercise an unrepresentable simulation stamp through an injected clock input and verify a return to a fresh epoch. Measure coast and rest independently using the stationary reference in the validation guide (AC-05–AC-07, SC-002).
- [X] T022 [P] [US2] Extend `src/robot_drive/test/test_drive_launch.py` to exercise normal-interface renewal followed by publisher loss and expiry, receipt of a rejected request without renewal, and a fresh valid command after expiry (AC-06, AC-07).

### Implementation

- [X] T023 [US2] Complete ROS lifecycle bookkeeping and reset queue clearing in `src/robot_drive/include/robot_drive/drive_ros.hpp` and `src/robot_drive/src/drive_ros.cpp`. Preserve rejection reason and count when a valid command follows in the same step, use the same acceptance timestamp for deadline and published state, and serialize validity and placeholders per the contract. Reuse the policy from T006.
- [X] T024 [US2] Complete paused, reset and rewind behavior and first-step effort cutoff in `src/robot_drive/src/drive_system.cpp`. Clear stale commands and advance the epoch on reset or clock rewind. Inhibit effort, commands and publication outside the supported clock range and resume on a representable reset or rewind. Use an isolated ROS context, and verify cleanup. Validate passive settling with the loss settings in `src/robot_drive/config/drive_model.yaml` and keep any fixture-derived adjustments traceable.
- [X] T025 [US2] Run the lifecycle cases in `src/robot_drive/test/test_drive_core.cpp`, `src/robot_drive/test/test_drive_ros.cpp`, `src/robot_drive/test/test_drive_gazebo.cpp` and `src/robot_drive/test/test_drive_launch.py`. Retain per-step receipts, deadline, effort, rest bounds and recovery evidence under `log/track_drive_validation/`.

**Checkpoint** — Stop and loss of valid renewal remove effort on schedule. The robot settles to rest and accepts a fresh command.

## Phase 5 — User Story 3 · Verify motor behavior under load (P2)

**Goal** — Reproduce the supplied speed points and show both motor pairs acting through their front sprockets. Unequal resistance must slow the loaded side in measured simulation.

**Independent test** — Run a free-shaft bench at zero, intermediate and rated opposing load in both directions for each voltage. On the robot, check front torque sums, rear passivity and speed ordering with resistance applied on each side in separate runs.

### Tests

- [X] T026 [US3] Add whole-robot drive pairing and unequal-resistance tests in `src/robot_drive/test/test_drive_gazebo.cpp`. Observe each front shaft's two motor contributions and shared actual speed, passive rear motion, matched-resistance reference and repeat with the load on each side. Check measured shaft speed and propulsion from independent Gazebo state (AC-09, AC-10, SC-003, SC-004).

### Implementation and verification

- [X] T027 [US3] Add independently configured passive shaft resistance for whole-robot trials in `src/robot_drive/test/test_drive_gazebo.cpp`. Record the load and compare the effort consumed by physics with the two reported contributions. Use the already qualified single-shaft bench as a separate reference.
- [X] T028 [US3] Qualify the drive model in `src/robot_drive/config/drive_model.yaml` and `src/robot_drive/robot_drive_model/model.py` against the load and paired-drive cases from T026. Validate profile constants, propelling speed ceilings with integrated physics, side-load response within the modeled range, and timestep convergence. Document any necessary contact or loss calibration with measured evidence.
- [X] T029 [US3] Run the profile cases in `src/robot_drive/test/test_drive_core.cpp` and rerun both the qualified shaft bench and the whole-robot load and pairing cases in `src/robot_drive/test/test_drive_gazebo.cpp`. Save measured steady rpm, load, torque and pose traces for AC-08–AC-10 under `log/track_drive_validation/`.

**Checkpoint** — The shaft fixture reproduces the table points and the whole robot demonstrates measured load response on both sides.

## Phase 6 — Project checks and review

- [X] T030 [P] Finalize the five CTest registrations in `src/robot_drive/CMakeLists.txt` and enforce them in `scripts/check.sh`. Keep `test_drive_core`, `test_drive_ros` and `test_drive_model` in fast mode. Label `test_drive_gazebo` and `test_drive_launch` as `gazebo` for full mode. Preserve baseline and head checks and detect missing registrations.
- [X] T031 [P] Document the normal launch, both profiles, expiry, passive head in the drive model, existing head-only launch, roller approximation and simulation limitations in `README.md`, `src/robot_drive/README.md` and `specs/002-moving-tracks/quickstart.md`. Make the example commands match the implemented contract.
- [X] T032 Run `./scripts/check.sh` and `./scripts/check.sh --full` and verify the GUI-mode entry point. Record commands, reported and unique test counts, failed/skipped checks, fixture calibration and durable trace/xUnit locations in `specs/002-moving-tracks/verification.md` (FR-008, SC-001–SC-004).
- [X] T033 Request an independent `reviewer` subagent to assess the implementation against `specs/002-moving-tracks/spec.md` and `specs/002-moving-tracks/verification.md`. Record the review and any unverified behavior in `specs/002-moving-tracks/review.md`.
- [X] T034 Resolve blocking findings in the affected `src/robot_drive/` files, rerun affected checks and obtain reviewer confirmation. Record final results and any open non-blocking findings in `specs/002-moving-tracks/verification.md`, `specs/002-moving-tracks/review.md` and `memory.md`.

## Dependencies and execution order

- Setup T001–T003 precedes the foundation. T004 and T005 can start independently after setup. Register the core suite and record its failing cases in T004 before T006 or T007. T009 follows T006–T008 and the shared build setup.
- After T009, prepare the shaft bench in T010 and its tests in T011. T012 verifies the bench before US1 begins chassis contact qualification.
- US1 follows the foundation. Write T013–T015 before their respective production changes. The ROS adapter enables the Gazebo system. The plugin and launch enable T019.
- US2 has an independent one-command test and uses US1's adapter, launch and Gazebo system. Write T020–T022 before final lifecycle work. T023 and T024 precede T025.
- US3 uses the already qualified bench and the US1 model and ROS/Gazebo command path. Complete US2's edits to the common Gazebo test before adding the load cases there. T026 precedes T027–T029.
- Complete all story checkpoints before full qualification. T030 and T031 have separate file ownership. T032 precedes T033 and any review fixes in T034.

### Parallel example — US1

After the foundation, work on T013 (ROS integration), T014 (Gazebo maneuver tests), and T015 (launch smoke) in their separate test files. Treat package registration changes as shared work.

### Parallel example — US2

After US1, extend the ROS, Gazebo and launch tests in T020, T021 and T022 in separate files. The lifecycle implementation waits for those test cases.

### Parallel example — US3

The standalone bench world in T010 can be written while defining bench assertions in T011. Converge these before the qualifying run in T012. Whole-robot cases share the Gazebo case file with US2, so finish T021 before adding T026.

## Implementation strategy

Use US1 as the first simulation MVP for drive and steer, with the shared policy providing startup and expiry protection. Complete US2 before treating the drive as qualified for use. Add US3 to validate the documented loaded speed behavior and shared front drive. Close the feature only after the standalone story checks, project gates and required independent review pass.

## Acceptance traceability

| Coverage | Tasks | Observable evidence |
| --- | --- | --- |
| AC-01, AC-02, AC-03 · FR-001, FR-002 · SC-001, SC-004 | T013–T019 | Signed chassis translation/yaw and measured shaft direction, including reversal |
| AC-04 · FR-001, FR-004 · SC-001 | T004, T007, T014, T019 | Steady speed ordering at matched load |
| AC-05, AC-06, AC-07 · FR-005, FR-006 · SC-002 | T004, T006, T015, T020–T025 | Command and measurement validity, deadline range, step-aligned cutoff, rest and recovery |
| AC-08 · FR-004 · SC-003 | T004, T007, T010–T012, T029 | Actual shaft rpm and externally specified torques |
| AC-09, AC-10 · FR-003 · SC-003, SC-004 | T005, T008, T017, T026–T029 | Pair speed and torque, passive rear motion, and unequal-load speed ordering |
| FR-007, FR-008 · SC-001, SC-002, SC-003, SC-004 | T003, T009, T013–T025, T029–T034 | State provenance, case traces, registered test results, and independent review |

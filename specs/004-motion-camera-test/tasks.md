# Tasks: Head, tracks and camera in one simulated run

Use the [specification](spec.md), [plan](plan.md), [research](research.md), [data model](data-model.md), [observation contract](contracts/observations.md) and [validation guide](quickstart.md). All paths below start at the workspace root. Each checkbox represents work still to do. `[P]` marks work that can proceed alongside its named partner once prerequisites are complete.

## Phase 1 — Setup

- [X] T001 [P] Add test dependencies for robot_drive, gz_transport_vendor and gz_msgs_vendor to `src/robot_camera/package.xml` and check the installed drive Python messages and model generator are importable after the workspace build.
- [X] T002 [P] Write initial fast fixture tests in `src/robot_camera/test/test_motion_camera.py` for a single combined URDF, preserved drive joints, one head actuator, one calibrated sensor, one world Sensors system and the four surveyed panels. Check the source URDF remains intact.
- [X] T003 Register `test_motion_camera` in `src/robot_camera/CMakeLists.txt` and the fast registration list in `scripts/check.sh`. Build, confirm discovery and demonstrate the T002 failures before adding the fixture.

## Phase 2 — Shared fixture and measurements

Complete these prerequisites before the story phases. All scenarios use the same test infrastructure.

- [X] T004 [P] Generate drive then actuated-camera URDFs and the OGRE2 world in `src/robot_camera/test/motion_scene.py` from installed resources. Apply “A red +X, B green +Y, C blue −X, D magenta −Y” with inward-facing 0.08 m squares at 0.075 m height and 1.093 m radius. Enable the two native traces for this fixture.
- [X] T005 [P] Add optional native image header tracing to `src/robot_camera/test/camera_pose_recorder.cpp` and link Gazebo Transport 13 and Messages 10 under BUILD_TESTING in `src/robot_camera/CMakeLists.txt`. Save sequence and stamp independently of pose rows, handle callback shutdown and preserve the original recorder mode.
- [X] T006 [P] Add fast contract cases in `src/robot_camera/test/test_motion_camera.py` for all four colors, missing, ambiguous and clipped masks, interior holes, incorrect IDs, invalid calibration, stale or duplicate captures, missing pose rows, rewind across phases, a skipped native sequence, an empty capture period with consecutive sequence numbers, a complete period with no visible target, and incomplete verdicts. Use a fake clock to test separate 60 s checkpoint deadlines, timeout, cancellation and cleanup. Demonstrate failures before adding the new logic.
- [X] T007 Extract reusable surveyed-corner projection and mask bounds in `src/robot_camera/test/camera_geometry.py`. In `src/robot_camera/test/motion_geometry.py` identify “one complete unambiguous landmark” from RGB before checking expectation, require inner ⊆ observed ⊆ outer, and derive midpoint and inclusive height intervals. Run the existing camera geometry cases and new synthetic checks.
- [X] T008 Compose the head launch with the generated model, rendered world, drive and recorder library paths and camera bridge in `src/robot_camera/test/conftest.py`. Reuse domain reservation, unique partition, process groups, cancellation and bounded teardown. Keep generated files and logs in an isolated run directory.
- [X] T009 Build the continuous observer in `src/robot_camera/test/motion_run.py` from the existing camera observer. Require “adjacent iterations at 1 ms” and “one epoch and exact stamp equality” for required captures. Retain needed pairs before eviction, reject duplicates before overwrite and preserve native cursors through transitions. Validate calibration and optical TF. In `src/robot_camera/test/motion_checks.py` check native sequence adjacency and occupancy of every complete configured capture period across phases, including transit and stops.
- [X] T010 Implement checkpoint reporting in `src/robot_camera/test/motion_run.py` with fixed 60 s wall deadlines per checkpoint, early process-exit detection and cancellation. Save expected and observed ID, times, poses, images, measurements, bounds and errors even on partial runs under `log/motion_camera_validation/`. Include the first failed interval and retain continuity and command evidence. Fail an incomplete run (FR-006).
- [X] T011 Run `test_motion_camera` and the previous camera tests via `src/robot_camera/CMakeLists.txt`. Confirm composition, original fixtures, mask checks and failure paths. Inspect the converted model for both systems and a single head camera before starting rendered motion.

## Phase 3 — User Story 1 · Recognize four sides of the scene (P1, MVP)

**Goal.** Establish the link between measured track rotation and the public camera view (AC-01, AC-02, FR-001, FR-003, SC-001).

**Independent test.** Run `test_circuit` from rest facing A. Observe A moving left on a right turn and right during recovery. Confirm A, B, C, D, A at the starting heading and four positive crossings.

### Tests first

- [X] T012 [P] [US1] Add synthetic cases in `src/robot_camera/test/test_motion_camera.py` for yaw wrap, reversal, no motion, missing quarters, exact hits, sequence gaps, a wrong bracketing ID, reversed image shifts, coast beyond budget, timely renewal or STOP exactly at expiry, a late renewal with the EXPIRED sample missing, a lost intermediate acceptance, reversal across a state gap and harmless dropped repeated states.
- [X] T013 [P] [US1] Write `test_circuit` in `src/robot_camera/test/test_motion_camera_gazebo.py` using the isolated fixture. Require level pitch, actual rotation, fresh images, correct order and physical rest after STOP. Allow empty transit views.
- [X] T014 [US1] Register `test_motion_camera_gazebo` with the gazebo label and recorder environment in `src/robot_camera/CMakeLists.txt` and the simulation list in `scripts/check.sh`. After registration set the rendered suite’s CTest `TIMEOUT 0` property like `test_camera_gazebo`. Verify the effective timeout and label via CTest JSON and keep the bounded waits from T010. Confirm T012 and T013 fail for the missing behavior and the new rendered suite stays outside fast mode.

### Implementation

- [X] T015 [US1] In `src/robot_camera/test/motion_checks.py` accumulate signed shortest-step yaw from the original resting heading. Check “ordered positive crossings of 90°, 180°, 270° and 360°” against B, C, D, A. Require “native sequences n and n+1” spanning each crossing with both IDs correct, or a single exact-angle capture. Reject skipped steps and missing evidence.
- [X] T016 [US1] In `src/robot_camera/test/motion_checks.py` check signed short turns against idle yaw drift and opposite horizontal shifts with “strictly separated intervals in the expected direction”. Implement the data model’s two-second idle reference and physical rest windows from planar poses and rates. Exercise equality and continued-coast boundaries in `src/robot_camera/test/test_motion_camera.py`.
- [X] T017 [US1] Implement the drive command and state contract in `src/robot_camera/test/motion_run.py`. Use the 6 V profile with 0.25 s simulated expiry, 0.5 drive and 0.05 s wall refresh. Check fresh acceptance, active direction, feedback, explicit stop and zero torque. In `src/robot_camera/test/motion_checks.py` validate the [drive command evidence](data-model.md#drive-command-evidence) through each renewal, reversal and STOP. Report step gaps and fail on epoch changes, rejection, late or missing acceptances. Stop renewal and attempt STOP on all exits.
- [X] T018 [US1] In `src/robot_camera/test/motion_run.py` capture the resting A view, turn right by one sixth of the horizontal field of view, recover left through the original heading, continue through the four crossings and stop. Preserve the same yaw origin. Capture both sides of each crossing while continuing to process control and camera events.
- [X] T019 [US1] Run T012 and `test_circuit` using `specs/004-motion-camera-test/quickstart.md`. Confirm the native sequence increments, moving-frame pose agreement, rendered palette, horizontal signs, crossing evidence, command deadlines and final rest. Diagnose any mismatch before qualification and record the run in `specs/004-motion-camera-test/verification.md`.

## Phase 4 — User Story 2 · Look up and down (P2)

**Goal.** Demonstrate both vertical shifts and return to neutral with the tracks stopped (AC-03, AC-04, FR-004, SC-002).

**Independent test.** Run `test_pitch` facing A from a fresh start. Each of four views must agree with the corresponding measured head pose, including residual pitch at neutral.

### Tests first

- [X] T020 [P] [US2] Add projected pitch cases to `src/robot_camera/test/test_motion_camera.py` for downward and upward row shifts, swapped signs, overlapping bounds, interrupted holds, a stale neutral image and a neutral return with residual pose differences. Test a valid pitch on a coasting base, a missing rest sample and rest exactly at the frozen bounds.
- [X] T021 [P] [US2] Write `test_pitch` in `src/robot_camera/test/test_motion_camera_gazebo.py` using four settled views of the same A with no drive request. Require a measured chassis rest window ending at every capture. Verify the new tests expose the missing pitch sequence before implementing it.

### Implementation

- [X] T022 [US2] Add pitch checks to `src/robot_camera/test/motion_checks.py`. Require the up view below and the down view above the initial neutral image with disjoint row intervals. Check both axes for all captures and subtract opposite interval endpoints for neutral return. Reuse T016 to require measured rest over the two seconds ending at each pitch capture.
- [X] T023 [US2] Implement “neutral → +15° → −15° → neutral” in `src/robot_camera/test/motion_run.py` using the public pitch target and existing Hold rule. Start each hold after its command, require three continuous simulated seconds within ±2° and select a later in-band image meeting the chassis rest check within the same checkpoint deadline.
- [X] T024 [US2] Run the fast pitch cases and standalone `test_pitch` per `specs/004-motion-camera-test/quickstart.md`. Record four pitch traces, rest maxima and bounds at each view, observed centers, intervals and return displacement in `specs/004-motion-camera-test/verification.md`.

## Phase 5 — User Story 3 · Approach and complete the run (P3)

**Goal.** Verify approach and then qualify the three maneuvers together (AC-05, AC-06, FR-002, FR-005, FR-006, SC-003).

**Independent test.** Run `test_approach` directly from the surveyed start. Confirm A grows after forward travel and stopping short of its plane. Run `test_combined` separately to prove continuity across all actions.

### Tests first

- [X] T025 [P] [US3] Add synthetic approach and continuity cases in `src/robot_camera/test/test_motion_camera.py` for reverse travel, range increasing, touching height bounds, clipped A, positive, zero and negative plane clearance, contact during coast with a clear endpoint, a moving endpoint, missing phases and a replaced run or epoch. Include a camera interruption between valid checkpoints and a missed drive deadline followed by recovery.
- [X] T026 [P] [US3] Write `test_approach` and `test_combined` in `src/robot_camera/test/test_motion_camera_gazebo.py`. Require the former to work from a fresh start and the latter to retain a single fixture and verify the full capture timeline and drive command history through every transition. Confirm the new cases fail before implementation.

### Implementation

- [X] T027 [US3] In `src/robot_camera/test/motion_checks.py` require “positive forward travel, reduced range and increased height” using the leg’s initial forward axis, idle drift, measured optical-center range and disjoint inclusive height intervals. Check “positive clearance throughout approach and coast” at every physics step through the final capture using `clearance(t) = x_A − max_x_robot(t)` in world coordinates over the entire collision geometry. Reject zero or negative clearance and record the minimum and its time.
- [X] T028 [US3] Add the approach leg to `src/robot_camera/test/motion_run.py`. Take a level resting view of A, drive forward and request STOP at one quarter of nominal optical depth. Track clearance through coast and capture the final full A view only after measured rest. Run `test_approach` independently.
- [X] T029 [US3] Compose the pitch, short right turn, left recovery, circuit, stop and approach legs in `src/robot_camera/test/motion_run.py`. Keep one observer, control session and robot, capture fresh baselines between legs and require every checkpoint in order. Require T009 camera continuity from the initial neutral image through the final stopped view and T017 acceptance coverage for each motion interval. Preserve the earliest failure and all available evidence.
- [X] T030 [US3] Execute `test_combined` twice from separate fresh starts using `specs/004-motion-camera-test/quickstart.md`. Check each run’s continuous timeline and all AC-01 through AC-06 results. Record each directory, capture periods and gaps, drive acceptance coverage, four pitch rest checks, minimum clearance and time, ranges, heights and any failures in `specs/004-motion-camera-test/verification.md`.

## Phase 6 — Polish and cross-cutting verification

- [X] T031 Update `src/robot_camera/README.md` and verify `specs/004-motion-camera-test/quickstart.md` against the actual focused commands, fixture prerequisites, evidence locations and failure diagnostics.
- [X] T032 Run `./scripts/check.sh` and then `./scripts/check.sh --full`. Archive each result before the next gate clears it. Check the rendered suite’s effective timeout and label, nonzero case counts, all four rendered cases and previous subsystem results. Record errors, failures, skips and unverified behavior in `specs/004-motion-camera-test/verification.md`.
- [X] T033 Request independent review from the reviewer subagent against `specs/004-motion-camera-test/spec.md`, the changes and `specs/004-motion-camera-test/verification.md`. Resolve blocking findings, repeat affected checks and gates after fixes, and record final disposition, remaining findings and limitations in the verification record and `memory.md`.

## Dependencies and execution order

`Setup → shared fixture → US1 → US2 → US3 combined run → final gates and review`

- T001 and T002 feed T003. T004–T006 can start after T003. Finish T007–T011 before story work.
- US1 owns shared drive and rest logic. US2 reuses T016 rest logic and runs independently of the circuit. The independent approach reuses US1 drive helpers. T029 requires the tested legs from T019, T024 and T028.
- Work in priority order because the stories extend the same modules. Within each phase, exercise failing tests before implementation, then run each focused case before integrating. Serialize simulator runs.

## Parallel examples

| Story | Independent work after prerequisites |
| --- | --- |
| US1 | T012 synthetic yaw and image cases alongside T013 rendered circuit assertions |
| US2 | T020 projection and hold cases alongside T021 rendered pitch assertions |
| US3 | T025 synthetic approach failures alongside T026 rendered approach and continuity assertions |

## Implementation strategy

Deliver the measured circuit through T019 as the first milestone. Add head pitch and approach as independently selectable cases. Reuse those same legs in the continuous scenario. The final verdict requires successful combined runs, regression evidence and review.

# Feature Specification: Head, tracks and camera in one simulated run

**Feature directory** `specs/004-motion-camera-test`\
**Created** 2026-12-09\
**Status** Planned, revised 2026-12-13

## User Scenarios & Testing

### User Story 1 — Recognize the four sides of the scene (P1)

A developer places four fixed, visually distinct landmarks around the robot on level ground. A is ahead, B is left, C is behind and D is right, relative to the starting robot. The operator can tell which way the robot has turned by looking at the pictures.

**Independent test.** Start at rest facing A with the head level. Turn left with the tracks and measure signed chassis rotation continuously from the start, including across the heading wrap.

| Accumulated left turn | Landmark identified in the camera |
| --- | --- |
| 0° | A, the starting landmark |
| 90° | B, initially on the left |
| 180° | C, initially behind |
| 270° | D, initially on the right |
| 360° | A again |

- **AC-01.** The starting image identifies A. For each subsequent row in order, consecutive measured headings bracket the specified angle in the commanded direction. The consecutive camera captures bracketing that crossing both identify the expected landmark. A capture exactly at the crossing suffices on its own.
- **AC-02.** While the same landmark remains fully visible with the head level, a short left turn moves its center rightward in the image and a short right turn moves it leftward. Compare fresh before-and-after images for each turn and verify the corresponding sign of measured chassis rotation.

### User Story 2 — Look up and down at one landmark (P2)

A developer can see whether a fixed landmark moves in the expected direction when only the head is commanded to move.

**Independent test.** With the tracks stopped facing A, capture A at neutral pitch, at a settled upward pitch, at a settled downward pitch and again at neutral. Choose valid pitches that keep A fully visible. At each of the four captures, verify chassis rest from measured motion over the preceding rest window, including the capture.

- **AC-03.** Relative to the first neutral view, A's center appears lower in the upward-looking image and higher in the downward-looking image. Both locations agree with the projected landmark position for the measured pose at capture.
- **AC-04.** After returning to neutral, a fresh image identifies A at its predicted position, accounting for residual measured pose differences between the two neutral captures.

### User Story 3 — Approach and see the landmark grow (P3)

A developer can verify forward travel from both the robot's movement and the change in apparent size of the object ahead.

**Independent test.** With the head level and A fully visible, capture a starting view, drive forward toward A and capture the view after stopping closer to it.

- **AC-05.** Measured chassis displacement is forward and camera-to-landmark distance decreases. A's full outline is visible in both captures and its measured pixel height increases beyond their combined measurement uncertainty. The robot maintains positive clearance from A’s plane throughout travel and coast, including the final stopped pose.
- **AC-06.** One automated run completes AC-01 through AC-05 using the same robot, landmarks and continuously active camera. From the starting pose, exercise pitch and return to neutral, make a short right turn and recover the starting heading with a left turn, perform the four-quarter circuit, then approach A. Each phase inherits the preceding state. Verify continuous capture at the configured camera rate from the initial neutral image through the final stopped view, including transit and stops.

### Edge Cases

- Identical first and last images cannot establish a full turn. Every intervening signed crossing and expected identity is required.
- A landmark may leave the view between checkpoints. An absent, clipped or ambiguous target at a required observation fails that checkpoint.
- A stale or repeated capture, an image without corresponding measured pose, or a simulation rewind invalidates the affected comparison.
- A camera interruption between otherwise valid views, an expired drive command during motion, or insufficient evidence to rule out either fails the run. Identify the affected interval even if later observations recover.
- If a heading is never reached or a frame never arrives within the bounded observation procedure, report the unmet checkpoint and fail the run.

## Requirements

### Functional Requirements

- **FR-001.** Provide a repeatable starting pose and four stationary landmarks recognizable by appearance at the four specified bearings (AC-01).
- **FR-002.** Run the maneuvers through the existing track and head controls and obtain images from the public robot camera. All motion between checkpoints must come from those controls, in one uninterrupted simulation (AC-06).
- **FR-003.** Independently verify signed chassis motion and image observations at all cardinal checkpoints and during both directions of turn (AC-01, AC-02).
- **FR-004.** Verify the head settling criterion and measured chassis rest at all four pitch observations. Compare landmark identity and position at each (AC-03, AC-04).
- **FR-005.** Verify approach by measuring actual forward displacement, decrease in range and increased apparent height of the same landmark (AC-05).
- **FR-006.** Report expected and observed identity, acquisition times, measured poses and relevant image measurements and bounds for each checkpoint. Identify missing evidence by checkpoint. Overall success requires every checkpoint to pass (AC-01 through AC-06).

### Key Entities

- **Landmark** — a fixed test object with a known world position, geometry and visually distinguishable identity.
- **Checkpoint** — a stage that relates measured robot motion to a camera observation from the same run.

## Success Criteria

### Measurable Outcomes

- **SC-001.** The images show A, B, C, D, A in that order across five headings. All four measured crossings and both horizontal displacement signs pass.
- **SC-002.** All four pitch views identify A at the position expected for the measured pose. The two opposite pitches yield opposite vertical displacements relative to neutral.
- **SC-003.** The approach yields a measurable increase in landmark height alongside a decrease in range. The whole sequence can be rerun from its documented starting state with an automatic verdict for every stage, including camera continuity and drive command coverage between observations.

## Assumptions and verification

- The combined test uses successive maneuvers on one robot. The head supplies pitch and the tracks supply yaw. The cardinal angles are observation checkpoints during a turn. The existing drive contract specifies continuous commands and stop without an angular stopping-accuracy guarantee.
- All six acceptance scenarios require automated Gazebo verification. Known images and heading traces can exercise the individual measurement and rejection rules. The existing subsystem tests remain in use. Physical hardware and general-purpose object recognition are outside scope.
- Use the established calibration, capture-time pose association and pixel uncertainty approach. Before qualification, derive comparison bounds from the calibrated image grid, visible geometry and pose uncertainty. Choose fixture dimensions and capture spacing that keep required outlines visible and predicted shifts distinguishable beyond those bounds.
- Dependencies are specified in [head control](../001-head-control/spec.md), [track drive](../002-moving-tracks/spec.md) and [head camera](../003-head-camera/spec.md).

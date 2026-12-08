# Feature Specification: Head-mounted color camera

**Feature directory** `specs/003-head-camera`

**Created** 2026-12-07

**Status** Draft for planning

**Input** Add a simulated head camera and verify what it sees using the agreed stationary-marker method.

## User Scenarios & Testing *(mandatory)*

### User Story 1 - See what the robot faces (Priority: P1)

An operator starts a head-enabled simulation and receives color images looking forward from the robot's head. A consumer can interpret each image using its capture time, optical frame and camera calibration.

**Independent test.** Run the stationary robot headlessly with the head level. Place a flat red marker at a surveyed position straight ahead against a contrasting background. Read images and calibration through the robot's public interface.

1. **AC-01.** Given a running simulation, when a consumer subscribes, it receives decodable color frames at distinct, increasing simulation capture times. Image dimensions and optical frame agree with the corresponding calibration. The optical frame can be located relative to the head at capture time.
2. **AC-02.** Given the level head and fully visible marker, when a fresh frame is captured, the marker is distinguishable by color and its measured horizontal and vertical position agree with the expected projection.

### User Story 2 - Aim the camera with the head (Priority: P2)

An operator can look up and return to the original view using the existing head pitch control.

**Independent test.** Keep the robot base and marker stationary in the same scene. Capture the level view, command a valid upward pitch, then command neutral. At each pose use the existing [head settling criterion](../../src/robot_head/README.md) and a frame acquired after settling. Choose a pitch that keeps the whole marker visible and produces a displacement distinguishable at the configured resolution.

1. **AC-03.** When measured pitch settles upward, the marker center appears on a larger image row than at neutral. Its measured row and column agree with the projection for the actual pose at capture.
2. **AC-04.** When measured pitch settles back at neutral, the marker returns to its predicted neutral location. Compare the two neutral observations allowing for measured residual pose differences and the localization uncertainty of both captures.
3. **AC-05.** Given a scene with the marker entirely outside the field of view, a fresh color image still arrives and contains no marker. Verification distinguishes this valid image from a missing frame.

### Edge Cases

- A queued neutral image delivered after a pitch command cannot establish arrival at the new pose. Evaluate acquisition time and measured pose within the same simulation run.
- A missing frame, mismatched calibration, unavailable pose or ambiguous marker in a positive fixture fails the corresponding check. A partially clipped marker is unsuitable for a full-marker position measurement.
- A stationary or frozen image stream cannot pass the full sequence solely by advancing its timestamps.

## Requirements *(mandatory)*

### Functional Requirements

- **FR-001.** The simulated robot MUST expose a forward-facing color view from a fixed mount on its actuated head during headless operation (AC-01, AC-02).
- **FR-002.** Consumers MUST be able to associate an image with its simulation acquisition time, optical coordinate frame, dimensions, and calibration for interpreting pixel positions (AC-01 through AC-04).
- **FR-003.** The rendered view MUST follow actual head motion through upward pitch and return to neutral, with a consistent mounting pose relative to the head (AC-02 through AC-04).
- **FR-004.** A visible fixture marker MUST appear where the specified camera geometry predicts at each measured pose. The camera MUST also deliver the scene when the marker is outside the view (AC-02 through AC-05).

### Key Entities

- **Color frame and calibration.** One captured view and the optical geometry needed to interpret it. Image rows increase downward.
- **Head-mounted optical frame.** Camera origin and viewing axes fixed relative to the moving head.
- **Verification marker.** A stationary colored shape with known world geometry, used only in the test scene.

## Success Criteria *(mandatory)*

### Measurable Outcomes

- **SC-001.** An automated headless run receives successive usable frames and matching calibration and locates the optical frame at capture time (AC-01).
- **SC-002.** All three observations in the neutral, up, neutral sequence pass the two-axis position check. Upward head motion produces a downward marker displacement and the return is repeatable within the derived bounds (AC-02 through AC-04).
- **SC-003.** The out-of-view case yields a fresh frame with zero detected fixture markers (AC-05).

### Verification basis

Use ROS integration checks for frame content layout, metadata and frame association. Use a rendered Gazebo system test for visibility, orientation and movement. For each pose compare the marker detected in actual pixels against its projected footprint, using the surveyed marker geometry, the specified mount, independent simulator body/head pose at acquisition, and the camera calibration. Use the same position definition on both sides, for example the midpoint of the marker's image bounding box. Keep observations and predictions independent.

Before implementing the acceptance test, derive horizontal and vertical error bounds from projected edges on the configured pixel grid, marker edge localization and bounded pose/time uncertainty. Document the derivation and choose fixture geometry that separates the neutral and upward predictions even after applying those bounds. Fix the bounds before collecting qualification results. Retain capture times, measured poses, observed and expected pixel coordinates, bounds and pass/fail for each pose. Unit tests can exercise projection, marker localization and stale-frame rejection using known inputs.

## Assumptions

- The first milestone uses the existing actuated-head simulation with a stationary base. Combined driving and head operation, autonomous tracking and physical-camera qualification are separate capabilities.
- One simulated color camera is sufficient. Resolution, field of view, update rate and mount dimensions are planning choices for a reproducible simulation fixture. No physical camera model or performance target has been selected.

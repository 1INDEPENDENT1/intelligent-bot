# Moving Tracks review

## Preliminary source review

An independent reviewer inspected the command policy, Gazebo system, model,
test registrations, and initial evidence. The review found no blocking
production defect in the source available at that stage.

| Finding | Change |
| --- | --- |
| Native tests inherited the parent ROS domain and Gazebo partition, risking cross-talk with another running simulator. | Added a native test runner that reserves a ROS domain for its child and sets a unique Gazebo partition. |
| The ROS test sample could be confused with an earlier observation. | The test issues a new step identifier for each observation and accepts the matching sample. |
| The retained physics-run telemetry did not preserve enough data to audit individual motor feedback and command timing. | The fixture retains both sides of the comparison, including individual motor speeds and torques, command receipt and deadline fields, validity, and chassis motion. |

## Evidence review and corrections

The reviewer independently checked speed and lifecycle traces, including
the pre-calibration failure evidence. The review confirmed the isolation and
stale-sample fixes, and found three assertions worth strengthening:

- AC-09 now requires positive physical torque on both front shafts during
  the paired comparison.
- AC-10 now compares matched ROS and physics samples, with equal requested
  drive and positive individual motor torque within the rated envelope.
- The unsupported-clock case now injects movement outside that range and
  checks the largest representable physics step, zero effort, and reset.

The three affected cases passed a fresh isolated rerun. The retained xUnit
and traces are in `log/track_drive_validation/release-2026-12-02/review-refresh/`.
The independent reviewer accepted the Moving Tracks implementation and evidence
after inspecting the corrections and fresh XML and traces. The reviewer
recomputed all eight signed maneuvers and both reversals, matched the speed
and torque against physics on 167 refreshed steps per voltage, and confirmed
the supported timing and rest evidence. No blocking or non-blocking finding
remains for Moving Tracks. The overall project gate is recorded separately in
[verification.md](verification.md).

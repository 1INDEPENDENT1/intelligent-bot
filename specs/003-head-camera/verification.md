# Head-camera verification

## Environment and scope

ROS 2 Jazzy and Gazebo Harmonic under Ubuntu 24.04 WSL2 with Cyclone DDS.
Tests use the simulated stationary actuated-head robot. Combined driving and
physical optics, calibration and hardware remain outside this qualification.

## Focused evidence

Evidence lives in `log/head_camera_validation/`. The first standalone EGL
probe produced native camera calibration. The installed default and headless
camera launches delivered advancing RGB and calibration pairs with the
expected ROS QoS and static transform. A +15° command moved the head into the
existing ±2° target band in both launch modes. The probe results and logs are
in `implementation/{gui,headless}-{results,normal}.log`.

The focused rendered suite passed all five cases, including an independently
mounted static reference camera. The four product cases verify AC-01–AC-05.
See `calibration-render.log`, `camera-focused.xml` and the run directories
named in the log. Each projected position below uses the independent native
head pose at the exact capture timestamp.

| Observation | Capture time (sim s) | Observed column, row | Allowed column | Allowed row |
| --- | ---: | --- | --- | --- |
| Neutral before upward motion | 3.1 | 339.5, 240.0 | 339.0–340.0 | 239.5–240.5 |
| Upward hold | 8.5 | 340.0, 381.5 | 340.0–341.0 | 381.5–382.5 |
| Neutral return | 13.9 | 339.5, 253.0 | 339.0–340.0 | 252.5–253.5 |

The row increased by 141.5 pixels. The two neutral captures correspond to
different measured pitches within the specified hold band. The return
displacement agreed with the two pose-dependent intervals. The separate
negative scene delivered a valid image with zero marker pixels.

## Iterations and qualification status

The initial rendered check could not start the static fixture bridge because
the installed ROS CLI lacks the optional run verb. The fixture now uses the
installed bridge executable directly. The initial advancing-images check also
caught an inferred projection focal length of 554.25624847 px instead of
the configured 554.25625842 px. The model now supplies identical explicit
pinhole intrinsics and projection. The known-pose check and the independent
pixel bounds passed with this configuration.

A world override containing a space and apostrophe failed a focused argument
test. The description launch now supplies a shell-quoted absolute world path
to the upstream Gazebo launcher. The first full project run was interrupted to
make the fix. Its cancellation results and the overlapping fast attempt are
retained separately. The restart kept installed symlink paths intact. See the retained gate logs for
the intermediate failures and the final pass.

## Final project gates and review

- `./scripts/check.sh` returned zero with 155 reported results.
- `./scripts/check.sh --full` returned zero with 207 reported results, including
  all 37 individual camera cases across four suites. Both gates had zero errors,
  failures and skips. Colcon totals include CTest wrapper results. See
  `implementation/{fast,full}.log` and the archived xUnit results beside them.
- Independent review found a risk of cross-epoch frame pairing and a weak
  hold-continuity check. The observer retains its native pose cursor across
  phases and rejects rewind in the pose or camera stream. Holds require both
  consecutive iterations and consecutive 1 ms timestamps. The reviewer
  accepted the correction after the two new rewind tests failed before it and
  the revised interface suite passed 15 cases. The full gate ran the revised
  tests. No review findings remain open.
- In the final full gate the analyzed frames at 3.1, 8.6 and 14.0 simulation
  seconds measured centers (339.5, 240.0), (340.0, 381.5) and (339.5, 253.0).
  Each frame joined to the exact native step. The captured actual pitches were
  0.0000°, 13.7058° and 1.2945°. The 141.5 px downward shift and the neutral
  return passed the pose-dependent checks. The out-of-view case received a
  fresh frame with zero red marker pixels. The two advancing RGB frames
  and their calibration were retained as separate observations.
- The standalone quickstart CLI probe confirmed camera metadata, stream QoS,
  the optical transform, command publication and measured feedback. The
  guide now supplies message types explicitly for startup before discovery.
  The probe found no test fixture endpoints in the ordinary world. See
  `implementation/quickstart-cli.log`. GUI streaming was checked through
  ROS observations. The Gazebo window was not visually inspected.

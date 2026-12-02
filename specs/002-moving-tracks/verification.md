# Moving Tracks verification

Environment: Ubuntu 24.04 WSL2, ROS 2 Jazzy, Gazebo Harmonic and Cyclone DDS.
All motion evidence uses the simulated robot or shaft fixture. Installed motor
voltage, encoder calibration, physical track contact and hardware motion remain
unverified.

## Qualification status

Moving Tracks passed its 75 individual cases and independent review. The
fast project gate passed 120 reported results (113 individual cases). The
initial full project gate reported 166 results and four failures. These were
three existing head-control cases with missing feedback provenance and their
CTest wrapper. All Moving Tracks cases passed in that run. An additional
native drive rerun with the strengthened assertions passed all 21 cases.

Under sequential scheduling, all package tests passed, including all 17
head-control simulation cases. A subsequent result audit reported 166 results
with zero errors, failures, or skips. The first serial wrapper exited before
its own summary because `scripts/check.sh` was changed while Bash was running
it. Both the parallel failure and this serial run are retained under
`parallel-first-run/` and `sequential-suite-first-run/`.

The full check now schedules package tests sequentially by default. With
the final script held fixed and no executor override, both
`./scripts/check.sh --fast` and `./scripts/check.sh --full` returned zero.
The fast gate reported 120 results (113 individual cases), and the full
gate reported 166 results (155 individual cases), both with zero errors,
failures, or skips. The full gate includes all 17 existing head-control
simulation cases. Final logs and xUnit are under
`log/track_drive_validation/release-2026-12-02/`. The independent review
accepted Moving Tracks. See [review.md](review.md).

## Focused evidence

| Check | Result and retained evidence |
| --- | --- |
| Original fast project gate | 66 reported results, zero errors, failures or skips after restoring the LF executable entry points. |
| Core policy and motor model | 16 expected failing cases before implementation, then 17 passing cases both standalone and through CTest. |
| Generated model | 29 positive and negative cases passed, including conversion, geometry, scope of reflected inertia, and decimal timeout boundaries. |
| Standalone Gazebo motor bench | Two cases passed with both shaft directions and three loads per profile. Retained `motor_bench_green.xml` and the negative `motor_bench_red.xml` under `log/track_drive_validation/`. |
| Headless drive launch | Three cases passed in the initial run, covering forward/stop, publisher loss and recovery, and rejected launch timeout. |
| GUI drive launch | Forward/stop passed after the inertia adjustment using the same launch with `gui:=true`. Retained `release-2026-12-02/gui.xunit.xml`, log, and measured state trace. GUI rendering was not inspected visually. |
| First integrated fast gate | 119 reported results (112 individual cases), zero errors, failures or skips. This count predates the new front inertia test. |

The free-shaft bench measured 52, 41, and 30 rpm at 3 V, and 105, 82.5,
and 60 rpm at 6 V, in zero-to-rated load order. In each profile it measured
the same absolute magnitudes in both directions.

## Moving Tracks acceptance evidence

In the full run the drive package completed all 21 native Gazebo cases and
all three normal-launch cases. The final review added three stronger
assertions to the native suite. All three affected cases passed in a fresh
isolated rerun. Individual XML, native physics and ROS CSVs, and the independent
calculation summary are under `log/track_drive_validation/release-2026-12-02/`.
The extra rerun has separate XML and traces in its `review-refresh/` directory.

| Requirements | Observed result |
| --- | --- |
| AC-01, AC-02 | On the floor, forward and reverse trials at 3 V moved approximately +0.124 and −0.124 m along the starting heading. At 6 V the corresponding changes were +0.249 and −0.250 m. Counter-rotation gave signed yaw of approximately ±0.885 rad at 3 V and ±2.308 rad at 6 V over the fixture maneuver. |
| AC-03, AC-04 | Both reversal orders changed measured shaft signs and subsequent chassis travel. At matched resistance the 0.75 drive request produced higher steady shaft speeds than 0.25, including at the refined timestep. The disabled-effort control could not satisfy the motion predicate. |
| AC-05, AC-06, AC-07 | Verified zero startup effort, explicit stop and zero-drive stop, renewal, exact per-step expiry, rejected input, pause and reset, and feedback loss/recovery. The additional clock case sent a request outside the wire range and verified no state past its last representable step, zero drive and a fresh unpowered reset. |
| AC-08 | The measured bench results above reproduce both catalog points and the intermediate-load result in both directions. |
| AC-09 | Both fronts received positive summed torque, two motor observations matched each actual shaft, and the rear rollers rotated passively. Grounded peak speeds while propelling were 47.768 rpm at 3 V and 96.277 rpm at 6 V in the full-drive paired tests. |
| AC-10 | With the complete chassis fixed above ground, matched shafts ran at 7.868572 rad/s. Applying passive resistance to either side reduced that shaft to 5.928978 rad/s at both 1 ms and 0.5 ms. Matched ROS samples establish equal 0.75 requests and positive per-motor torque within the 6 V rated bound. |

Stop/rest evidence uses unchanged planar pose within the observation resolution
over contiguous two-second windows and near-zero shaft measurements. Raw
Gazebo twist retains small contact-solver numerical variation. The test trace
preserves the raw values for inspection. The unequal-load stand isolates shaft
response from ground constraint forces. The on-floor directional tests retain
the normal contact geometry.

## Diagnostic runs

The first whole-robot run exposed numerical sprocket overshoot, plus unresolved
stop, reset, feedback and unequal-load assertions. The prior 0.00001171875 kg·m²
front-roller inertia was below the explicit 1 ms integration bound for the
paired torque slope. The drive model now models a provisional extra
0.000043 kg·m² per driven shaft. The targeted rerun passed the paired speed
ceiling and feedback interruption. Prior failures remain recorded under
`build/track_impl/e2e-full.log` and `e2e-retest.log`; their results do not
count toward final acceptance.

The workspace dependency prefix under `build/track_ros_dependencies` was
used for the missing Jazzy ROSIDL generators. The normal dependency is declared
in the drive package manifest. The test runner reserves isolated ROS and
Gazebo discovery namespaces for physical tests.

# Validate the combined motion and camera test

These commands target the planned suite after implementation. Use Ubuntu 24.04 in WSL with the [workspace prerequisites](../../README.md), drive message generators and a working OGRE2 EGL renderer.

## Build and run focused cases

```bash
cd ~/robot_ws
source /opt/ros/jazzy/setup.bash
source scripts/ros_env.sh
colcon build --symlink-install
source install/setup.bash
ctest --test-dir build/robot_camera --show-only=json-v1 -R '^test_motion_camera_gazebo$'
ctest --test-dir build/robot_camera --no-tests=error --output-on-failure -R '^test_motion_camera$'
ctest --test-dir build/robot_camera --no-tests=error --output-on-failure -R '^test_motion_camera_gazebo$'
```

Check the rendered registration for the `gazebo` label and `TIMEOUT` property of zero. The fast cases must exercise the independent 60 s checkpoint deadlines with a simulated wall clock, including timeout and cleanup. To select an individual case, prefix the rendered CTest command containing `--output-on-failure -R '^test_motion_camera_gazebo$'` with `PYTEST_ADDOPTS='-k test_circuit'`, replacing the name as needed. Run the full suite without a selection filter.

| Case | Expected observations |
| --- | --- |
| `test_circuit` | A at rest, A moves left on a right turn and right during recovery, then B, C, D, A at the four positive quarter-turn crossings. |
| `test_pitch` | A at neutral, lower on head-up, higher on head-down, then back within its projected neutral bounds. Each of the four capture-ending rest windows passes. |
| `test_approach` | Measured forward travel, reduced range, greater pixel height, strictly positive minimum plane clearance through coast and physical rest. |
| `test_combined` | Pitch, right turn, left recovery, full turn and approach in one run with a single camera and continuous pose history. Check all complete camera periods, native sequence adjacency and the drive acceptance chain through each STOP. |

For a pitch change the fixture first commands the leading edge of the ±2° band. It sends the exact target at the measured crossing, then starts the hold. The four evaluated targets remain 0°, +15°, −15° and 0°. See `head_targets` in `run.json` for the command history.

Repeat `test_combined` from a new launch. Inspect the two distinct directories under `log/motion_camera_validation/` using the [contract](contracts/observations.md). Check each crossing against native sequence numbers, stamps and public images. Verify that every gap in drive steps is accounted for by on-time acceptances. Inspect the minimum signed clearance and pitch rest maxima. Confirm the synthetic cases reject a mid-run camera stall, a hidden expiry followed by recovery, a moving pitch view and zero clearance. Review the first missing or failed checkpoint before retrying.

## Project gates

```bash
./scripts/check.sh
./scripts/check.sh --full
colcon test-result --verbose
```

Archive fast results before the full gate clears them. Confirm the fast suite is registered, the rendered suite is selected only in full mode, all four rendered cases actually ran and the prior subsystem tests pass. Record failures, skips, reruns and reviewer disposition in `specs/004-motion-camera-test/verification.md`.

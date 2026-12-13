# Design decisions for the motion and camera test

## One simulated robot

**Decision.** Build a temporary drive URDF with `robot_drive_model.model.generate_model`, pass it through `robot_camera.simulation_model.generate_model` and supply the result to [head_control.launch.py](../../src/robot_head/launch/head_control.launch.py). Use the camera world generator, installed camera bridge configuration and both plugin directories. Keep this composition under `robot_camera/test` with a test dependency on `robot_drive`.

**Rationale.** The [drive launch](../../src/robot_drive/launch/drive.launch.py) generates a passive head. The [camera launch](../../src/robot_camera/launch/head_camera.launch.py) starts from the baseline chassis. The camera generator already adds the actuated head. Composing the generators once preserves the drive joints and avoids duplicate worlds and controllers.

**Alternative considered.** A new public launch would expand the interface for a test-only request. Starting both launches would give independent robots.

## Landmark identity and geometry

**Decision.** Adapt the [existing scene](../../src/robot_camera/test/camera_scene.py) to four inward-facing 80 mm squares at height 75 mm and radius 1.093 m from the initial base origin. Use emissive red, green, blue and magenta on neutral surroundings, with shadow casting and antialiasing disabled as in the camera fixture. Identify the colored component from the whole RGB image before looking up its expected location. Derive label masks from the active channels of the fixture colors. Validate the palette on rendered views before qualification.

**Rationale.** The level lens is nominally 93 mm ahead of the base. At 1 m depth the calibrated focal length gives 44.34 pixels of height. At 0.75 m the prediction is 59.12 pixels. The two opposite 15° pitch commands keep the target near the center column with room for its outline. Actual comparisons use the [projected pixel cells](../../src/robot_camera/test/camera_geometry.py) at measured poses. Retain the original red-marker entry points and use the same corner projection and mask arithmetic.

**Alternative considered.** Selecting a target by predicted bearing alone could accept a wrong image. Comparing raw red-pixel counts could mistake a different target or clipping for growth.

## Timing at a crossing

**Decision.** Record native image header sequence and simulation stamp on the Gazebo image topic alongside the [physics trace](../../src/robot_camera/test/camera_pose_recorder.cpp). Use distinct output streams. Join public image and calibration pairs and the native body and head rows by exact acquisition stamp. Confirm sequence increments on the installed sensor and check moving captures against their projections before qualification.

**Rationale.** The installed Gazebo Sensors 8 camera uses Sensor::AddSequence. Its header data carries `seq`. The [observer](../../src/robot_camera/test/camera_observer.py) matches ROS pairs by stamp but evicts older pairs and can overwrite duplicates. A native sequence gap at the required crossing leaves adjacency unproven. A render or pose mismatch must be diagnosed before qualifying motion.

**Alternative considered.** Adjacent received ROS images and a nominal 10 Hz period cannot rule out a dropped delivery. Wall-clock receipt order also includes bridge delay.

## Evidence between observations

**Decision.** Monitor native image sequence and occupancy of complete capture periods on the simulation clock. Check every acceptance from idle through STOP against the previous motion deadline. Retain the existing public camera observations and best-effort drive subscription.

**Rationale.** A sensor can pause and resume with the next sequence number. The [camera profile](../../src/robot_camera/config/camera.yaml) supplies the period. Conversely, a skipped sequence leaves missing evidence even if both surrounding periods contain frames. For drive, [DriveRos::advance](../../src/robot_drive/src/drive_ros.cpp) accepts incoming commands before calling [DrivePolicy::update](../../src/robot_drive/src/drive_policy.cpp). An acceptance at the prior deadline is timely. The state exposes cumulative acceptance and rejection counts and the last acceptance stamp. These let the observer distinguish a dropped repeated state from a missing acceptance.

**Alternative considered.** Checking only checkpoint images and the latest drive state can miss a camera pause or a temporary expiry. Requiring every best-effort drive sample would also fail when the same command remained valid across a dropped state.

## Motion control, stopping and uncertainty

**Decision.** Use the [drive launch test](../../src/robot_drive/test/test_drive_launch.py) profile and refresh policy. Trigger the short right recovery after a measured right turn of one sixth of the 60° horizontal field of view. Reverse into a left turn, observe the recovery crossing and continue left to 360° relative to the original heading. Command stop after crossing. For approach, request stop after one quarter of the nominal 1 m optical depth in forward travel. These are fixture stimuli. Judge actual travel, visibility and clearance through coast.

**Rationale.** [Existing drive evidence](../002-moving-tracks/verification.md) reports about 0.249 m travel and 2.308 rad rotation in separate 6 V maneuvers. Timing alone cannot establish the angle. Reuse the planar part of [observed_bounds and expect_settled](../../src/robot_drive/test/test_drive_gazebo.cpp) with a no-drive reference on this robot at the actual fixture step. The acceptance criteria concern chassis rest. Retain state evidence for propulsion removal. Verify the resting window at each pitch capture because a chassis can coast without receiving a command. At each approach step subtract the forwardmost world X of the robot collision geometry from A's plane X. The inward normal of A points toward −X, so the closest point on the robot has the greatest world X.

**Alternative considered.** Treating STOP acknowledgment as rest misses coasting. An angular endpoint tolerance would introduce a positioning guarantee absent from the continuous drive contract.

## Suite deadlines

**Decision.** Match the [existing rendered test registration](../../src/robot_camera/CMakeLists.txt) by setting the CTest TIMEOUT property to zero after ament registers the rendered suite. Retain a fixed wall deadline for each checkpoint and the existing process cleanup bounds.

**Rationale.** The installed Jazzy `ament_add_test.cmake` defaults to 60 seconds per registered test. The four rendered cases share one registration. Giving the whole suite one checkpoint budget can interrupt evidence collection or teardown.

**Alternative considered.** A larger guessed outer timeout would still couple independent cases to one wall-clock limit.

All distances and pixel estimates above are design calculations. The combined launch, renderer, sequence, and stop procedure require implementation-time verification.

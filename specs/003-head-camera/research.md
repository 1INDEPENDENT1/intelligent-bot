# Head-camera design decisions

## Mount and integration

Use the existing actuated head. The [URDF](../../src/robot_description/urdf/robot.urdf) places the 45 mm radius sphere at the pitch pivot. Set the monocular sensor origin 46 mm forward on the head centerline. This clears the sphere by 1 mm and preserves the existing inertial and collision models. The Gazebo sensor looks along head +X. The coincident ROS optical frame looks along its +Z, with +X right and +Y down. A sensor mounted on the chassis would miss head motion.

The [head launch](../../src/robot_head/launch/head_control.launch.py) accepts a preconfigured URDF, and the [description launch](../../src/robot_description/launch/gazebo.launch.py) shares it between the spawner and state publisher. Reuse this path and the head generator. The description launch fixes the world to minimal.sdf and the spawner to world name minimal. Pass through an optional world file and EGL switch, keeping the camera world named minimal. Generate it from the installed baseline world with the Sensors system added. Keep marker and pose instrumentation test-only.

## Rendering and transport

Choose the installed Harmonic camera sensor and Jazzy parameter bridge. The local world currently loads physics, user commands and the scene broadcaster. A camera needs the Sensors system and a render engine on the server. Select OGRE2 and EGL in camera headless mode. An empty GUI session or successful model conversion supplies no evidence of rendered pixels. Validate the installed renderer using the actual launch before accepting the feature. [Gazebo headless rendering](https://gazebosim.org/api/sim/8/headless_rendering.html)

The native camera produces both RGB and pinhole calibration and can put the same optical frame and simulation stamp on both messages. Use native gz.msgs.Image and gz.msgs.CameraInfo conversions. This avoids a custom camera driver or fabricated calibration. Use matching gz and ROS topic names. The image topic's sibling camera_info is also the native default. [Gazebo Sensors 8.2.2](https://github.com/gazebosim/gz-sensors/blob/gz-sensors8_8.2.2/src/CameraSensor.cc) · [Jazzy bridge conversions 1.0.22](https://github.com/gazebosim/ros_gz/blob/1.0.22/ros_gz_bridge/src/convert/sensor_msgs.cpp)

## Timing and independent evidence

Record native head and body world poses on every unpaused PostUpdate in the verification world. Gazebo Sim 8.11.0 passes the applied scene time into the sensor update. Join by that simulation nanosecond. ROS delivery time and the unstamped public pitch scalar are unsuitable for identifying a rendered pose. Keep this recorder out of the public interface. Read the actual link poses after fixed-joint reduction. [Gazebo Sensors system](https://github.com/gazebosim/gz-sim/blob/gz-sim8_8.11.0/src/systems/sensors/Sensors.cc)

## Fixture and pixel uncertainty

Use a square, flat emissive red face, 80 mm wide, facing world −X. Its world center is (1.093, −0.035, 0.075) m. With a nominal level robot on the floor the face is 1 m from the lens and straddles the forward ray. The small lateral offset exercises the image's handedness. A second isolated scene moves the same face to y = −2 m, fully outside the frustum. Use an achromatic background, no noise, blur, distortion, glare or filtering across pixel cells. Use only the front face for the red surface. Classify red as R > max(G,B) with neutral lighting and achromatic surroundings. Verify the fixture colors and absence of other red components in the chosen view, including the robot.

Use 640 × 480 RGB, square pixels, 60° horizontal field of view, 10 Hz simulation update setting and 0.01–5 m clipping for the prototype. The nominal focal length is 320 / tan(30°) = 554.256 pixels. Set explicit centered intrinsics and use the same consistent monocular projection. At nominal pitch 0°, +15°, 0° the expected marker bounding-box center rows are approximately 240, 396, 240. Across the existing ±2° settling band the predicted neutral center spans approximately rows 220–260 and the upward center 374–418. Even at +17° the lower edge is near row 442 of 480. These are geometry calculations. The acceptance oracle uses the measured pose and both axes as specified in the [data model](data-model.md). A fixed displacement threshold would confuse residual pitch with lens or mount error.

## Implementation checks left to run

Validate crop-free projection, exact capture-step association, pixel-grid convention, color separation and EGL on the installed stack. Run synthetic pixel-grid cases before collecting qualification runs, and run a separate known-pose rendered fixture to establish that the chosen sampling convention holds. If a premise fails, diagnose and correct it, version any justified design revision and repeat all affected cases. No runtime measurement or physical calibration is claimed here.

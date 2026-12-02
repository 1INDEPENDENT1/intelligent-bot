# Feature Specification: Moving Tracks

**Feature Branch** `002-moving-tracks`

**Created** 2026-11-23

**Status** Draft

**Input** Give the robot forward, reverse, left-turn, and right-turn commands. Simulate the speed and loaded behavior of the pictured geared DC motors and verify the tracks in several operating situations. The user confirmed that a movement command stays active until stopped or it expires.

## User Scenarios & Testing

### User Story 1 – Drive and steer (Priority P1)

As an operator, I can drive the robot forward or backward and turn it left or right from its current heading.

**Why this priority** — The robot needs all four basic maneuvers before higher-level behaviors can drive it.

**Independent Test** — Start from rest on a level surface with traction. Run each command from a known pose at a supported nonzero drive setting. Record actual track directions and the chassis pose in the simulation world.

**Acceptance Scenarios**

1. **AC-01** — Given the robot is at rest, when it receives a forward or reverse command, then both tracks propel it in that direction, and chassis displacement projected onto its starting forward axis has the corresponding positive or negative sign. The two sides receive matching drive requests on the level test surface.
2. **AC-02** — Given the robot is at rest, when it receives a left-turn or right-turn command, then the tracks counter-rotate. The right track drives forward for a left turn and the left track drives forward for a right turn. Actual chassis heading changes in the commanded direction.
3. **AC-03** — Given the robot is moving forward or backward, when it receives the opposite valid command, then actual track speeds change sign and subsequent chassis displacement follows the new direction. The previous command is no longer active.
4. **AC-04** — Given a selected motor profile and the same test load, when the operator commands two distinct positive drive settings within the usable speed range, then the higher setting produces a higher measured steady output speed.

### User Story 2 – Start, stop, and recover (Priority P1)

As an operator, I can keep driving while I renew a command and stop the robot with an explicit stop or by letting the command expire.

**Why this priority** — The robot needs predictable behavior when the operator releases control or communication is lost.

**Independent Test** — Observe command state, applied drive, track speed, and chassis motion across startup, renewal, explicit stop, expiry, invalid input, and recovery.

**Acceptance Scenarios**

1. **AC-05** — Given a fresh start without an active command, when the system runs, then the tracks receive zero propulsive drive. Given a moving robot on the level test surface, when it receives a stop command or a valid zero-drive request, then propulsive drive goes to zero for both tracks on the next control update and measured track speed and chassis motion settle to rest. When required front shaft feedback becomes unavailable during motion, both sides receive zero propulsive drive on the update that detects it. The system reports unavailable measurements and continues expiry processing. Restored feedback can resume an active command whose deadline has not elapsed. An expired command needs a fresh request.
2. **AC-06** — Given an active command, when a valid command renews it before the configured interval has elapsed, then the renewal restarts that interval. If no valid renewal arrives, then both tracks receive zero propulsive drive on the first control update at or after expiry. On the level test surface, motion settles to rest and remains stopped until a fresh valid command arrives.
3. **AC-07** — Given the robot is either idle or moving, when it receives an unsupported direction, a non-finite or out-of-range drive request, or a movement request whose deadline cannot be represented, then the request is rejected and does not renew the active command. A fresh valid command can start motion after a stop or expiry.

### User Story 3 – Verify motor behavior under load (Priority P2)

As a developer, I can exercise the four simulated gearmotors and compare measured output speed and torque with the attached motor data.

**Why this priority** — The simulation should show how motor capability affects track motion under load, including when the two sides have different loads.

**Independent Test** — Run a repeatable shaft-load test at both documented voltages and a separate whole-robot test with unequal resistance across the tracks.

**Acceptance Scenarios**

1. **AC-08** — Given either documented voltage profile at nominal supply and full drive, when a simulated motor runs at zero external shaft torque and then at the profile’s rated shaft torque, then its output speeds reproduce the corresponding no-load and rated points in the reference table. At an intermediate load, steady output speed is between the two reference speeds. Automated model tests cover both drive directions and all four motor instances.
2. **AC-09** — Given the two motors on each side drive a common front sprocket, when the robot drives from rest, then each pair contributes torque to its own track at a shared output speed. Both rear rollers remain passive. Propulsion from both tracks is observable at the chassis.
3. **AC-10** — Given equal drive requests and steady loads within the represented torque range, when resistance is increased on one side only, then that side shows a lower measured steady output speed while both sides retain the commanded drive direction. The recorded drive signals still show equal requests.

### Edge Cases

- Exercise startup with no command, zero drive, and the full-drive boundary.
- Verify renewal before expiry and removal of drive at expiry. Invalid requests near expiry cannot postpone it.
- Test forward-to-reverse and reverse-to-forward changes while moving, and verify restart after commanded stop and command expiry.
- Use a level surface with matched resistance for straight motion and turn-direction checks. A separate unequal-load test exercises the independence of the two sides.
- Check a motor at zero external shaft load, at its documented rated load, and at an intermediate shaft load. The intermediate full-drive output speed must be between the two documented speeds.
- In this feature, measure the direction of travel and turning. Stop distance, straight-line drift, turn radius, and absolute position and angle accuracy have no specified targets.

## Requirements

### Functional Requirements

- **FR-001** — The robot MUST accept forward, reverse, left-turn, right-turn, and stop commands. A movement request MUST provide a selectable drive magnitude from zero through full drive. A higher setting MUST yield a higher steady motor output speed when tested under a fixed load within the usable speed range.
- **FR-002** — Forward and reverse MUST request equal drive magnitude on the two sides in the same direction of travel. Left and right turns MUST request equal drive magnitude in opposite directions, with the track directions defined by AC-02.
- **FR-003** — The simulated drivetrain MUST represent two N20 geared DC motors per track. Each pair MUST transmit its combined torque to its front sprocket at a shared speed. The rear rollers MUST be passive. Combining two identical motors MUST preserve the selected per-motor speed reference.
- **FR-004** — The simulation MUST provide selectable nominal 3 V and 6 V profiles for the attached table’s 150 reduction column. The model MUST reproduce its no-load and rated points at full drive, lower output speed as opposing torque increases between those points, and respect the no-load output-speed ceiling while propelling under the tested load conditions. The reference data apply per motor at the gearbox output. Reverse uses the same magnitudes as forward in the initial model.
- **FR-005** — A fresh start MUST leave both sides unpowered. The latest valid movement command MUST stay active until it is stopped, superseded by a newer valid command, or expires. An explicit stop, valid zero-drive request, or expiry MUST remove propulsive drive from both sides. Expiry MUST use a configurable positive interval measured from receipt of the latest valid movement command, using simulation time for simulated runs. Required front shaft feedback loss MUST remove propulsive drive from both sides while command expiry continues. A stopped robot moving on the level test surface MUST settle to rest.
- **FR-006** — The command interface MUST reject unsupported directions and invalid magnitudes without activating motion, renewing an existing command, or blocking the next valid request. An unrepresentable deadline MUST be rejected without renewing the current command.
- **FR-007** — A verification run MUST expose the active command and stop or rejection reason, actual output speed and modeled torque for each motor, actual left and right track direction, and chassis displacement and heading measured in the simulation world. These observations MUST allow a test to distinguish a command from actual motion. The verification output MUST identify unavailable measurements.
- **FR-008** — The feature MUST have automated tests for all listed acceptance scenarios. Runs MUST identify the voltage profile and load condition and include measured outcomes for the scenarios that exercise motion.

### Key Entities

- **Movement command** — Direction and drive magnitude, with a validity interval and a stop operation.
- **Track drive** — Left or right front driven sprocket, two coupled motor outputs, track contact, and a passive rear roller.
- **Motor profile** — Nominal supply and gearbox reduction, with documented output speed at zero external load and rated output torque.
- **Motion observation** — Active drive request and stop or rejection reason, individual motor speed and torque, actual track direction, and measured chassis motion.

### Motor Reference Data

The attached photos show N20 geared DC motors with Hall encoders. The speed and torque values below are transcribed from the **150 reduction** column of the photo headed **CGM 12-N20VA-08200E**, which lists separate 3 V and 6 V tables. The reduction column is a nominal ratio, so 150 means approximately 150:1. Speeds are reported at the gearbox output.

| Nominal supply | No-load output speed | Rated output speed | Rated output torque per motor |
| --- | ---: | ---: | ---: |
| 3 V | 52 rpm | 30 rpm | 0.5 kgf·cm (about 0.0490 N·m) |
| 6 V | 105 rpm | 60 rpm | 1.0 kgf·cm (about 0.0981 N·m) |

The same tables list instantaneous allowable torque of 1.1 kgf·cm at 3 V and 2.2 kgf·cm at 6 V. These are brief-load ratings. The photos do not provide a stall point, acceleration response, full torque–speed curve, or unambiguous encoder counts per gearbox-output revolution. The motor tests use the documented steady-state points and verify the trend between them.

## Success Criteria

### Measurable Outcomes

- **SC-001** — All four direction tests show the expected actual track directions and chassis movement. Both forward/reverse transition orders show actual reversal. Two supported drive settings give measurably different output speeds in the expected order.
- **SC-002** — Startup, stop, zero-drive, expiry, renewal, invalid-input, and recovery scenarios all produce the expected command state and drive output. Both track speeds and chassis motion settle to zero at the simulator’s documented observation resolution in the level stop cases.
- **SC-003** — All four motor instances match both documented speed points for each nominal supply in each direction at model-test numerical precision. Intermediate loaded speed is between the two endpoints. A whole-robot unequal-load run shows the expected side-to-side speed ordering under matched requests.
- **SC-004** — The four-direction acceptance set runs under each motor profile and records actual chassis movement, individual motor outputs, and the behavior of the two front-driven track assemblies.

### Verification Methods

| Acceptance | Verification level | Evidence to assert |
| --- | --- | --- |
| AC-01, AC-02, AC-03 | Gazebo system | Actual track direction and signed chassis translation or yaw, including both reversal orders. Evaluate motion beyond the documented observation resolution. |
| AC-04 | Motor model unit test and Gazebo system | Compare steady output rpm at two supported drive settings under a fixed load. |
| AC-05, AC-06, AC-07 | Unit, ROS 2 integration and Gazebo system | Test expiry and invalid-input state transitions, exercise the normal command interface, and measure drive removal, settling, and recovery in simulation. Interrupt front shaft feedback, test restoration before and after expiry, and check deadline representability boundaries. |
| AC-08 | Motor model unit test and Gazebo motor load fixture | Check both reference points, speed signs, the no-load ceiling across the tested load range, and intermediate-load ordering. Record realized steady rpm under zero, intermediate, and rated test torque for both supplies using documented fixture resolution. |
| AC-09, AC-10 | Gazebo system | Measure paired motor speed and torque, front and rear drive roles, actual chassis motion, and the speed difference under unequal resistance. |

Planning must define the ROS 2 interface and how automated tests establish measurable motion, steady sampling, and rest from the selected simulation fixtures. Any comparison tolerance must be traceable to the reference or fixture resolution. These tests establish simulated behavior. Checking the actual gearbox, loaded speed, or encoder calibration requires measurements on the physical hardware.

## Assumptions

- The feature assumes four motors total, with two per track. Front drive means each pair powers its own front sprocket. The physical coupling and sprocket pitch geometry remain to be confirmed. Simulation geometry must be configurable so a prototype measurement can replace the initial geometry.
- The pictured 150 column is the provisional gearbox profile. The installed motor SKU, reduction, nominal supply, sprocket pitch geometry, and encoder count convention remain unverified. Both supply profiles can be exercised in simulation without assuming which one is installed.
- Left and right turns use counter-rotation. The user confirmed continuous commands that end on stop or expiry. No distance or angle completion target is defined.
- The current model has fixed track envelopes. The feature adds measurable simulation of track propulsion and chassis motion. Physical motor drivers, electrical and thermal behavior, encoder calibration, and hardware validation are outside this simulation increment.

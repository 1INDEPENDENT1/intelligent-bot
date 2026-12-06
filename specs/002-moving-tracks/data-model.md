# Moving Tracks Data Model

All times below are simulation times in the Gazebo adapter. All torque and speed values are for the gearbox output in SI units unless stated otherwise.

## Command and controller state

- **Command** — Direction enum and finite drive magnitude in [0, 1]. An accepted move maps to the signed pair in the [ROS contract](contracts/ros2-drive.md).
- **Controller state** — Active direction or STOP, set drive magnitude, accepted command sequence, cumulative rejection sequence and last rejection reason, drive state reason, and optional acceptance and deadline times. With no movement command, deadline is absent and both signed requests are zero.
- **Transitions** — Startup and reset enter unpowered state. Valid nonzero motion replaces both track requests and sets deadline to receipt simulation time plus the configured timeout. Explicit stop and zero-drive motion clear the deadline. Invalid input preserves the accepted command and deadline. Every update evaluates expiry using the simulation time of that update. At or after the deadline, remove torque from both sides unless a new valid command has already been accepted for that update. Restart after stop or expiry requires a fresh valid movement request.
- **Clock** — Use integer nanoseconds and the [ROS clock and expiry range](contracts/ros2-drive.md#clock-and-expiry-range). Check receipt time and remaining wire range before adding a timeout. A command with an unrepresentable deadline changes only rejection state. An unrepresentable simulator stamp inhibits drive and state publication until a representable reset or rewind. Pause keeps simulation time fixed. A rewind or reset clears the pending state and invalidates the previous time epoch. The child simulator has its own ROS context and cleanup must release it.

## Motor profile

| Profile | Reduction column | No-load speed rpm | Rated speed rpm | Rated torque kgf·cm | Brief allowable torque kgf·cm |
| --- | ---: | ---: | ---: | ---: | ---: |
| 3 V | 150 | 52 | 30 | 0.5 | 1.1 |
| 6 V | 150 | 105 | 60 | 1.0 | 2.2 |

Convert rpm by multiplying by 2π/60. Convert kgf·cm by multiplying by 0.0980665. Each profile must have positive rated and no-load speeds with rated speed below no-load speed, and positive rated torque below the brief allowable ceiling. Profile selection is fixed for one launch.

Let `u` be the signed drive request, `s = sign(u)`, `ω` measured signed output speed, `ω0` no-load speed, `ωr` rated speed, and `Tr` rated torque. Define `k = Tr/(ω0 − ωr)`. At zero drive return exactly zero. Otherwise the signed modeled motor torque is:

```text
Tmotor = s × clamp(k × (abs(u) × ω0 − s × ω), 0, Tbrief)
```

At full drive this produces zero torque at the no-load point and rated torque at the rated point, in either direction. The model contributes zero propulsive torque at or beyond the selected speed target in the requested direction. External forces can spin a joint beyond that target. Low-speed effort bounded by the brief allowable ceiling is an approximation for simulation and supplies no continuous hardware rating. The free bench has no drivetrain drag. Whole-robot passive losses are mechanically separate from motor torque.

## Track drive and observations

- **Track assembly** — Side, front sprocket, passive rear roller, two motor instances, and geometry configuration. Left and right fronts are each one physical shaft, with a shared actual velocity for their pair. Apply each pair’s signed torque sum to its own front joint, once each physics step. Rear support rolls through contact and receives no commanded drive torque.
- **Geometry and contact configuration** — Effective radius and width, axle spacing and mounting offsets come initially from [URDF geometry](research.md#track-contact-and-effort). Preserve the track visual and mount links. Simulated inertias, longitudinal and lateral contact parameters, and passive positive loss belong to the generated drive variant. Version the selected values with the model and document their derivation and measured fixture behavior during implementation.
- **Observation** — Track request is a command. Measured shaft velocity is a physics observation shared by the two coupled motors. Motor torque is modeled and transmitted to physics as pair effort. Chassis pose and twist are physics-reported world state. Align them by simulation timestamp. Pre-step front feedback validity determines whether effort can be applied. Per-side post-step shaft validity and chassis validity mark measured fields. Invalid fields carry the placeholders defined in the [ROS contract](contracts/ros2-drive.md#trackdrivestate).
- **Fixture load** — Controlled external torque per shaft on the free bench. A whole-robot unequal-load case introduces passive viscous resistance on one front shaft and records the installed resistance and resulting torque. The equal-load case uses identical left and right parameters.

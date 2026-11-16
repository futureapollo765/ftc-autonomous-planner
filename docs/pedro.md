# Pedro Pathing integration

The Pedro backend uses the real **Pedro Pathing 3.0.2** library for desktop path
geometry and robot following. New projects use the
[BIOBUZZ example](../examples/biobuzz-pedro.ftcplan.json). Existing Road Runner
projects keep their backend until the user changes **Motion library**.

## Pinned API and exported files

The desktop worker loads `com.pedropathing:core:3.0.2`; generated robot code adds
`com.pedropathing:revhub:3.0.2`. Artifact checksums are recorded in
[the worker lockfile](../jvm/pedro-worker/dependencies.lock.json). The verified
API source revision is
[`cf4be31449a8963af3a7ce7951de09fd163bbb3d`](https://github.com/Pedro-Pathing/PedroPathing/tree/cf4be31449a8963af3a7ce7951de09fd163bbb3d).

Pedro 3 names its straight primitive `Line` and connected paths `CompoundPath`.
Cubic curves use `BezierCurve`, wrapped in `AtomicPath` for heading
interpolation. Older Pedro 2 examples using `BezierLine` and `PathChain` are not
the generated API. The robot uses `Follower` with `Foresight` and the REV Hub
`Mecanum` drivetrain. These names and contracts come from the pinned
[Pedro source](https://github.com/Pedro-Pathing/PedroPathing/tree/cf4be31449a8963af3a7ce7951de09fd163bbb3d/core/src/main/java/com/pedropathing).

A Pedro bundle contains six Java files in the dedicated `ftcplan` package:
`PlannedPedroAuto`, `PlannerPedroRobot`, `PlannerPedroLocalizer`,
`PlannedPedroRoute`, `PlannedPedroConfig`, and `TrackingWheelMath`. It also
contains the original project, resolved motion, dependency manifest and an
integration guide. Add the two pinned Pedro Maven dependencies to TeamCode and
follow that generated guide. No Road Runner runtime APIs are used by these
classes. Enabled custom devices add `PlannedDevices.java` and route commands;
see [visual device configuration](devices.md). [The Android fixture](../fixtures/pedro/README.md) uses the existing
quickstart infrastructure with FTC SDK 11.0.0 to check compilation; that pin
does not assert compatibility with every other SDK release.

## Curves, headings and joins

A Bezier step has an endpoint, two absolute field-coordinate controls, a heading
mode, and an optional end heading for linear interpolation. The starting point
is the preceding positional endpoint or the routine's starting pose. The canvas
shows the selected curve's square C1 and C2 handles. Dragging an endpoint moves
its incoming C2 and the following curve's outgoing C1 by the same amount.

- **Constant** keeps the move's starting heading.
- **Linear** interpolates to the end heading by the shortest heading difference.
- **Tangent** points the robot along the curve's travel tangent. The starting
  robot heading should agree with that tangent to avoid a heading jump.

Consecutive lines and curves export together as one `CompoundPath`, with
Foresight path skipping enabled. A turn, wait or standalone device step separates
those path blocks. Device-action markers attached to moves leave the compound
path intact and change outputs once while the follower continues. They use
local geometric distance fractions and the follower's actual segment/curve
progress; see [marker placement and runtime semantics](devices.md#place-actions-along-a-path).
**Smooth join** aligns the selected curve's starting tangent with the previous
move's ending tangent, preserving the selected handle's length. At the first
curve it uses the starting heading. It supplies tangent-direction continuity;
it does not guarantee equal derivative magnitudes, curvature continuity,
continuous heading across different heading modes, or a physically achievable
speed through the join. Warnings identify mismatched neighboring tangents.

Relative turn commands preserve their direction and full revolutions. The robot
implementation accumulates IMU yaw changes and uses bounded heading targets to
retain turns larger than 360 degrees despite normalized Pedro pose headings.
Waits hold the current pose. Path completion uses position, heading and motion
tolerances; a timeout or stop ends the operation and zeros drive output.

Road Runner `spline` steps remain readable. When switched to Pedro, their saved
start/end tangents become cubic handles at one third of the endpoint chord
length. This is an approximation, so inspect the resulting route. Explicit
Bezier steps cannot be previewed or exported by the Road Runner backend; they
are rejected rather than silently changed to another curve type.

## Offset odometry compatibility

The generated `PlannerPedroLocalizer` implements Pedro's
[`Localizer`](https://github.com/Pedro-Pathing/PedroPathing/blob/cf4be31449a8963af3a7ce7951de09fd163bbb3d/core/src/main/java/com/pedropathing/localization/Localizer.java)
contract and reports pose and body motion. It supports either four drive
encoders plus the IMU or two or more tracking encoders plus the IMU. Each
tracking wheel may have its own position, rolling orientation, diameter,
decoded counts per wheel revolution and encoder polarity. Parallel or nearly
parallel layouts are rejected because both body translation axes must be
observable.

For wheel position `(x, y)` relative to the configured pose origin and rolling
angle `a`, the distance caused by rotation is:

```text
rotationOffset = x * sin(a) - y * cos(a)
translationAlongWheel = encoderDistance - rotationOffset * headingChange
```

The localizer solves all corrected wheel observations together for body
translation and uses the IMU for rotation. The same corrected observation window
supplies body velocity. Each encoder's configured polarity is applied once
after removing the SDK motor's operational direction. The localizer reads encoder devices
without resetting their counts or changing their mode, direction or power;
drivetrain initialization still configures the four drive motors.
Distinct tracking wheels must use distinct encoder devices; a wheel may share a
drive motor's hardware-map name when connected to that encoder input.

The pose origin must still be at the center of the supported rectangular
mecanum wheel layout. Pod offsets may be arbitrary relative to that origin;
an arbitrary drivetrain pose origin is not enabled by this feature. Direct
Pinpoint, OTOS, OctoQuad, vision and encoder-only heading adapters are not part
of this exporter.

Field poses stay centered, in inches and radians, with +X right, +Y up and
counterclockwise heading. Body +x is forward and +y is left. Changing the field
backdrop does not change localization. The online visualizer's nominal corner
frame differs by +72 inches in X and Y; that conversion is explicit and is never
silently added to exported robot code. See [field coordinates](field-map.md).

## Calibration and preview limits

Pedro tuning is stored separately from Road Runner feedforward and feedback.
It includes achievable forward/strafe speeds, natural deceleration, positional
and heading feedback, coast/brake feedforward, braking coefficients, completion
tolerances and timeout. Geometry or localization edits invalidate its recorded
basis. Export requires complete, reviewed tuning recorded as assumed or
measured. Example assumptions allow software checks; they are not robot
measurements. Drive-encoder localization also needs reviewed forward and lateral
encoder scales; tracking-wheel localization uses each wheel's own scale.

The runtime deceleration bound is capped to the smaller of the route's bound
and the forward/strafe natural decelerations, as required by Foresight. The
configured angular speed/acceleration fields are not runtime angular limiters
in this integration. Tune the follower on the actual robot.

The desktop worker samples the actual Pedro curves and heading interpolators.
It estimates playback time from dense distance/heading samples and nominal
speed limits; it does not model acceleration, braking, motor saturation or
tracking error. Output is marked `timing: "estimated"`. Some S-shaped curves
have a materially different Pedro internal arc-length estimate; the worker
warns and uses its dense sampling for playback distance. The internal length
also influences the robot follower's remaining distance, braking and heading
progression. Split curves with large discrepancies and verify them on the robot;
the preview correction does not repair Pedro's runtime arc-length estimate.
Stationary points and cusps are rejected before preview and export. Robot timing can
differ. [Worker details](../jvm/pedro-worker/README.md) describe the sampling and
parity checks.

Generated-route parity checks validate geometry through the same pinned Pedro
library, and Android compilation checks API compatibility. Neither establishes
physical odometry accuracy, clearance, match timing or competition readiness.
The BIOBUZZ schematic has no collision engine, and Pedro follows the authored
path without automatically routing around obstacles.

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

Enter a **Program title** and click **Export Pedro route (.java)** to download one
registered OpMode. Put the file in
`TeamCode/src/main/java/org/firstinspires/ftc/teamcode/ftcplan/`, beside
`PlannedPedroAuto.java`. Build and upload TeamCode, then select the entered
title under **Autonomous** on the Driver Station. Each file supplies its own
start pose, paths, speed limits, turns, waits and mechanism actions.

On first setup or when replacing an older runner, choose **Export full robot
setup** and follow its `INTEGRATION.md`. A compatible install provides
`PedroRoutine.java`, the routine-taking `PlannedPedroAuto` constructor,
`PlannedPedroRoute.withSpeed` and `PlannedPedroRoute.Marker`. In **Robot
inspector → Hardware → Single-file route compatibility**, select the last
exported setup or import the ZIP or manifest from the setup installed on the
robot. The planner checks each scheduled command and marker against those
bindings. With **Current project configuration**, it assumes that the project
matches TeamCode. The browser remembers filenames for programs it knows.
Programs authored elsewhere can also register menu titles on your robot.

The full setup includes the default route and project-specific configuration, both robot OpModes,
drive, localizer, mechanism and calibration helpers, plus the project, resolved motion,
manifest and integration guide. Install the generated sources and the pinned Pedro
and Dashboard dependencies in TeamCode. The Android fixture builds browser and CLI
exports independently against official FTC SDK 12.0.0. [Android fixture](../fixtures/pedro/README.md)

## Runtime configuration

Open your local project and review **Robot inspector → Tuning** before export.
The generated configuration carries each axis’s primary and secondary gains
and the signed braking coefficients at their saved precision. Pedro uses the
secondary gain below 2.5 inches of absolute position error and the primary
gain at or above that distance.

At INIT, a matching saved calibration on the Robot Controller overrides the
17 Foresight tuning values from the project. The optional **Saved calibration
profile ID** selects the private app directory
`files/<id>-tuning/foresight-v1.properties` and the fingerprint namespace.
Use the same ID as the calibration tool that wrote the file. The default is
`ftcplan`. When loading is enabled, a missing optional file uses project values.
An invalid file, a hardware mismatch or a missing required file blocks INIT.
The selected values also govern braking and endpoint settling.

The runtime applies the configured heading gain limit, continuous deadband and
maximum heading feedback after selecting the calibration. Pedro’s allocator
checks each mixed wheel against the live power cap. The exported drivetrain owns
the four drive motors in `RUN_WITHOUT_ENCODER`. The live wheel ceiling and the
fraction of calibrated path speed both default to 1.0. An explicitly saved
lower power cap still applies. The optional startup power ramp defaults to off.

The generated `PlannerForesight` follows the route's velocity and acceleration
constraints. At the start of coasting it seeds the target from measured speed.
On subsequent powered coast updates it advances from the previous constrained
target, counting at most 50 ms per update. This allows the target to rise while
the chassis is stationary. STOP zeros the outputs. Users can enable the additional
command-time power ramp for bench tests under **Robot inspector → Tuning →
Autonomous behavior**.

For braking, the follower uses the active profile’s signed coefficients in the
robot’s direction of travel. A positive quadratic coefficient uses Pedro 3.0.2’s
native inversion, including fits with a negative linear coefficient. A concave
fit uses the lower root on its increasing branch, capped at the vertex and the
calibrated directional speed. A linear fit uses distance divided by its slope
within that speed limit. The sign of the remaining distance sets the sign of
the braking target.

The OpMode owns the drive and configured mechanisms after START. Driver Station
and Dashboard report requested versus applied commands. Each power-mode motor
and CR servo receives a normalized SDK power request. An authored speed cap,
turn correction, braking, a saved calibration, or a mechanism's configured
power limit can yield commands below full output. The movement timeout applies
to a whole compound path. Use the passive sensor check for mounting and signs.

The FTC SDK accepts motor power between −1 and +1. Available battery voltage,
the in-line fuse, the hub's output current and thermal protection, drivetrain
load and wheel traction affect what the robot can deliver. Servo power is also
shared across the hub's servo supply. Measured motion depends on sensor
configuration and calibration. STOP and robot-controller disconnect protection
still apply. [REV Control Hub specifications](https://docs.revrobotics.com/duo-control/control-system-overview/control-hub-basics)

## Travel and stop timing

Select a line, spline or Bézier and open **Move timing**. **Use global speed**
inherits the route limit. **Speed limit** sets that move's linear ceiling.
**Target travel time** derives a ceiling from the move’s arc length divided by
the requested seconds. The global limit bounds both modes. Acceleration,
braking, heading and tracking error affect actual arrival time. Connected
moves can use different limits within one path.

**Wait after arrival** edits the Wait step immediately following the move. A
positive duration ends the current motion block and holds at the waypoint.
Zero removes that wait. A path action can still operate a mechanism while the
robot is traveling.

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

Consecutive lines and curves normally export together as one `CompoundPath`.
At a join with a travel direction change of 179° or more, the generator ends
the incoming path and brakes. The return path starts after two fresh observations
satisfy the endpoint pose and speed tolerances. A timeout aborts the route.
An action exactly at the incoming endpoint runs after settling and before any
action at the start of the return. These joins retain the drawn shape. For a
rolling turn, move the Bézier handles to draw a finite-radius arc and check
the preview. Smooth joins retain native Foresight path skipping. A turn, wait or standalone device step separates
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
Each pod needs a distinct encoder input. A drive motor or a mechanism in Power mode
can use the motor output on the same channel. For a shared mechanism, enter its
hardware-map name, hub and port as the pod's encoder source. The pod keeps its own
display name, direction and counts per wheel revolution. Install **Export full robot
setup** when updating TeamCode's hardware bindings.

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
speed limits. At reversal stops the preview estimates deceleration and restart
from the project limits. Physical settling time depends on measurements on the robot. Output is marked `timing: "estimated"`. Some S-shaped curves
have a materially different Pedro internal arc-length estimate; the worker
warns and uses its dense sampling for playback distance. The internal length
also influences the robot follower's remaining distance, braking and heading
progression. Split curves with large discrepancies and verify them on the robot;
the preview correction does not repair Pedro's runtime arc-length estimate.
Stationary tangents inside a single Bézier are rejected before preview and export. Robot timing can
differ. [Worker details](../jvm/pedro-worker/README.md) describe the sampling and
parity checks.

Generated-route parity checks validate geometry through the same pinned Pedro
library, and Android compilation checks API compatibility. Neither establishes
physical odometry accuracy, clearance, match timing or competition readiness.
The BIOBUZZ schematic has no collision engine, and Pedro follows the authored
path without automatically routing around obstacles.

## Recording a turnaround

Every completed active follower update records one sample in a 4,096-sample
ring. After drive and mechanism cleanup, the OpMode writes the retained samples
in order to `FIRST/data/planner-pedro-last.csv` on the controller. Copy this
file before the next run. The Dashboard summarizes the loop interval and sensor
read time about every 100 ms. The loop sleeps 10 ms after processing.

Inspect the rows before, during and after the path index changes. Target and
measured velocities are in fixed field X and Y (in/s). The target is Pedro’s
signed target speed projected onto the current path tangent. Positive
cross-track error puts the measured chassis left of the directed path. The
CSV records translation and heading corrections before wheel limiting, the
braking flag, and the four normalized wheel commands in FL/FR/BL/BR order.
Wheel commands describe software output. The transition row distinguishes a
mode change with no fresh correction calculation. NaN marks unavailable fields.

Loop, odometry observation and IMU acquisition times use the host monotonic
nanosecond clock. A zero IMU stamp or age of −1 indicates unavailable timing.
An advancing SDK timestamp records a new acquisition and cannot establish the
IMU chip’s internal refresh rate. Compare sensor-read durations and fused
observation sequence changes against alternating wheel commands before adjusting
gains. A driver that always reports zero uses encoder observations on the host
clock. With a timestamp-capable IMU, repeated or missing samples accumulate
encoder travel until the next coherent update. A sustained stale IMU (250 ms)
faults the run and releases the outputs.

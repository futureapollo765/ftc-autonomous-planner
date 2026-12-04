# Project format and frames

The version 1 JSON file is the authority for the editor, preview, and export. It stores distances in inches, angles in radians, and durations in seconds. The editor can display inches or millimeters and degrees or radians. Version 1 accepts a single project per file. Saving preserves fields with out-of-range values so incomplete edits can be resumed. Validation reports the affected field paths. Unknown calibration values serialize as JSON null.

Field coordinates are fixed at field center, with +X right and +Y up in the reference view. Heading zero faces field +X and increases counterclockwise. Screen Y increases downward, so screen conversion negates the field Y displacement. The body frame uses +x forward, +y left, and +z up. Wheel positions and the pose origin are stored relative to footprint center in those axes. Footprint drawing subtracts the pose origin before rotating and translating chassis points. Road Runner uses the same planar units and axes for the supported chassis.

FTC’s configured universal IMU reports robot-centric axes with +X right, +Y forward, and +Z up. A planner body vector `(x, y, z)` corresponds to FTC `(-y, x, z)`. Both frames share the positive counterclockwise yaw sense. The SDK applies the supplied Hub mounting adjustment. The localizer uses successive yaw deltas to update the initialized field heading. Set the logo and USB faces perpendicular to each other. [FIRST universal IMU documentation](https://ftc-docs.firstinspires.org/en/latest/programming_resources/imu/imu.html#axes-definition)

The `exportTarget` selects `pedro-3.0` or `roadrunner-1.0`. Existing projects retain their saved backend. Optional `field.layout` selects `biobuzz-2026` or `grid`; absence means grid. BIOBUZZ uses nominal 144-inch field dimensions and does not affect localization coordinates.

Line steps specify an absolute endpoint and hold robot heading. The resolver computes travel direction from successive positions. Spline steps in the JSON specify an endpoint and separate start and end travel tangents and also hold robot heading. Pedro converts legacy splines into cubic controls at one-third of the endpoint distance along each tangent; this preserves endpoint tangents, not the Road Runner spline shape. A turn is a signed relative rotation and retains the full number of radians.

Pedro `bezier` steps store absolute `x`, `y`, `control1: {x,y}`, `control2: {x,y}` and `headingMode` (`constant`, `linear`, or `tangent`). The previous endpoint supplies the start. Linear mode requires `endHeading` and takes the shortest rotation; use explicit turns for full revolutions. Tangent mode follows the curve's travel direction. Moving an endpoint carries its attached handles. Smooth join aligns the outgoing handle with the incoming travel tangent. Road Runner rejects these explicit cubic steps. See [Pedro compatibility](pedro.md) for continuity and timing limits.

A line, spline or Bézier may include `timing: {"mode":"speed","speed":12}` in
inches per second or `timing: {"mode":"duration","seconds":3}`. Omission inherits
the global speed. Travel duration uses the selected backend's path geometry.
A separate `{"type":"wait","seconds":1.5}` holds at the previous endpoint.
Device action steps and markers can address a stable actuator group ID in the
same `deviceId` field as an individual device. [Actuator groups](devices.md#actuator-groups)

## Custom devices

Optional `robot.devices` is an array of mechanism definitions; absence preserves legacy projects. Every definition has a stable `id`, display `label`, `hardwareName`, `enabled`, `direction` (`1` or `-1`), and `mount: {x,y,heading}`. Mount coordinates are stored relative to chassis center in inches and radians, like wheel positions. The inspector displays offsets relative to the pose origin. Mounts are visual references, not actuator kinematics or odometry inputs.

The `kind` discriminator selects these fields:

| Kind | Configuration |
| --- | --- |
| `motor` | `mode` (`power` or `velocity`), `maxPower`, `zeroPowerBehavior` (`BRAKE` or `FLOAT`), nullable `countsPerRevolution`, nullable `maxRpm`, nullable `velocityPidf: {p,i,d,f}` |
| `servo` | `minPosition`, `maxPosition`, nullable `stopPosition` in logical 0–1 units |
| `continuous-servo` | `maxPower` |

Velocity counts mean decoded counts per mechanism/output-shaft revolution, including gearing. Velocity targets use RPM and convert to ticks/second at the SDK boundary. Optional PIDF values are native FTC velocity-loop coefficients. Motor power and continuous-servo power use -1 to +1; the route editor displays percentages. Unused motor-mode settings remain stored but are not used by that mode. Disabled device drafts may be incomplete and are not bound by generated code.

A `device` route step stores `deviceId`, `command` (`power`, `velocity`, `position`, or `stop`) and a finite `value` for every command except `stop`. The command must match the enabled device's type/mode and configured limits. A positional-servo `stop` requires a configured stop position. Missing references, disabled referenced devices, incompatible commands and out-of-range targets are validation errors. Deleting a definition does not silently delete its route actions.

Standalone device steps have zero duration, retain array order, and end the current moving path block in both backends. Commands run after the previous motion step finishes under the selected backend's completion rules; physical endpoint accuracy still depends on tracking.

Each `line`, `spline` or `bezier` may also contain an optional `markers` array. A marker stores `{id, progress, deviceId, command, value?}`; `progress` is a finite fraction from 0 to 1 of that move's geometric arc length. IDs are unique project-wide and follow the same identifier rules as devices. Command modes and bounds use the same validation as standalone actions. Markers remain attached through curve edits and reordering, and do not split a motion block or alter its trajectory. Runtime order follows route order, then progress, then saved array order for ties. A move's 100% markers precede the next move's 0% markers and any following standalone command. Omitting `markers` preserves older project serialization.

Outputs persist through later moves and waits until changed or cleaned up; actions do not wait for measured motor speed or servo completion. Preview `deviceEvents` retain each event's `time`, `deviceId`, `command` and optional `value`; marker events additionally include `markerId` and `stepIndex`. Worker `motionPaths` contain each move's `stepIndex` and samples `{progress,x,y}` from the actual backend geometry for visual placement. Commanded preview state does not model mechanism physics. See [custom-device behavior](devices.md) for backend trigger semantics, runtime lifecycle and ownership rules.

## Drive geometry and counts

Wheelbase is the front-to-rear spacing between axle centers. Physical track width is the left-to-right wheel-center spacing. The executable profile supports a rectangular, axis-aligned, equal-diameter four-wheel layout with the pose origin centered among the wheels. With the robot front treated as +x, the visible top roller axles have a positive `dy/dx` slope at front-left and back-right and a negative slope at front-right and back-left.

The motor direction changes the SDK motor’s power and encoder reading conventions. The independent encoder direction is defined against SDK motor Forward, with the SDK motor-type behavior still in effect. Road Runner’s `RawEncoder` removes operational motor direction from SDK readings before applying encoder direction. The inspector reports the expected signs for the supported mecanum layout and assumes the entered directions match the robot. Decoder counts are counts per motor shaft revolution. Multiplying by motor shaft revolutions per wheel revolution yields decoded counts per wheel revolution. Keep encoder hardware-map bindings at the configured motor ports. [FTC RobotCore 11.0.0 source](https://repo.maven.apache.org/maven2/org/firstinspires/ftc/RobotCore/11.0.0/RobotCore-11.0.0-sources.jar) · [Road Runner FTC 0.1.25 source](https://maven.brott.dev/com/acmerobotics/roadrunner/ftc/0.1.25/ftc-0.1.25-sources.jar)

Tracking wheels can be added and removed in the robot inspector. The editor displays their x/y offsets relative to the configured pose origin. Stored positions remain chassis-relative to preserve the version 1 coordinate contract. Rolling direction is measured counterclockwise from body +x, independently of encoder polarity. Diameter and decoded counts per wheel revolution determine each wheel's inches-per-tick scale. Include any gearing in counts per wheel revolution.

The `tracking-wheels` localizer uses two or more wheels and the IMU. Legacy `two-pod` projects use the same computation with exactly two wheels. The wheel directions must resolve both body axes. Parallel and nearly parallel layouts produce actionable validation errors. Extra wheels contribute equally to a least-squares solution.

For a wheel at `(x, y)` relative to the pose origin with rolling angle `a`, the derived signed offset is `o = x sin(a) − y cos(a)`. Each wheel measures `d = cos(a) dx + sin(a) dy + o dHeading`. Both backends subtract `o dHeading` and solve the remaining equations for body translation, then integrate the body twist. Road Runner applies the same correction to wheel velocities using IMU yaw rate. Pedro derives velocity from the compensated displacement and heading change over the same sample interval. The project automatically recomputes cached `signedOffset` values when loading and saving, including older files with stale offsets.

Each tracking wheel has a label (`name`) and an optional Robot Controller motor-channel name (`encoderSource.hardwareName`). Older projects use the label for both. The localizer reads counts from the named channel using the pod's own direction, wheel diameter and encoder scale. Each pod needs its own encoder input.

A REV channel can power a drive motor or an open-loop mechanism motor while its encoder connector reads a passive pod. For a mechanism, use the same hardware-map name, hub and port on the motor and the pod source. The mechanism owns the motor output. A velocity-controlled mechanism needs its encoder input for its own feedback.

This generalizes the pinned quickstart's two-wheel rotational correction to arbitrary rolling orientations. [Pinned Road Runner two-wheel localizer](https://github.com/acmerobotics/road-runner-quickstart/blob/6e63a7792e9bb6958798bf46fc03d84765b50c51/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/TwoDeadWheelLocalizer.java)

## Calibration

Forward and lateral distance per tick and effective track width are Road Runner measurements or explicit assumptions. These values are independent of the physical wheelbase and track width. The forward-to-lateral scale ratio is the kinematics’ lateral multiplier. Maximum wheel velocity, profile acceleration bounds, and angular limits constrain commanded timing. Feedforward uses volts, volts·seconds/inch, and volts·seconds²/inch. For a quickstart coefficient expressed per encoder tick, divide by the forward inches-per-tick value to convert to the project units. [Road Runner tuning guide](https://rr.brott.dev/docs/v1-0/tuning/)

Recording a calibration as assumed or measured associates it with the current robot geometry, drive bindings, encoder settings, localizer, and IMU setup. Changes to those inputs make the calibration stale. Route edits, display preferences, and wiring-reference notes do not change the calibration basis. Stale kinematic values can preview the commanded path with a warning. Review and record the calibration again for export. The example is explicitly assumed and requires measurement and tuning before robot use.

Optional `pedroCalibration` holds independent Foresight tuning, provenance and calibration basis. It uses inches, radians, seconds and normalized motor power; it never reinterprets Road Runner gains. Pedro drive-encoder mode also uses the existing forward/lateral inches-per-tick scales. Tracking-wheel mode uses each wheel's scale and needs no Road Runner calibration. Pedro preview uses geometry and nominal limits, while export requires complete, reviewed Pedro tuning. Its angular limits describe playback estimates, not enforced robot constraints. Full parameter units and assumptions appear in [the Pedro guide](pedro.md).

The optional `robot.imu.mountingMode` selects cardinal mounting or an arbitrary
SDK intrinsic ZYX rotation in degrees under `rotationDegrees.{z,y,x}`.
`orientationConfirmed` records the physical check for the selected mount.
Pod wiring is stored under `encoderSource.hub` and `encoderSource.channel` (0–3).
Enabled mechanisms record their wiring as `hub` and `port`.

`pedroCalibration.forwardP` and `strafeP` are the primary gains.
`forwardSecondaryP` and `strafeSecondaryP` cover absolute errors below 2.5 inches.
Brake fits retain signed double values through editing, JSON and Java export.
When loading older measured projects, enter and review the missing secondary gains.
The optional `pedroRuntime` object stores the independent live wheel cap, normalized path speed fraction, heading
gain limit, deadband in degrees, maximum heading feedback, optional bench ramp switch and startup power per
second, the saved-profile flags and an optional `savedProfileId`. The default
ID is `ftcplan`. An explicit ID is 1–48 characters, starts with a lowercase
ASCII letter and may also contain digits and hyphens. It selects the calibration
file directory and fingerprint namespace on the Robot Controller.
[Runtime configuration](pedro.md#runtime-configuration)

SHA-256 project revisions cover the complete canonical project. Configuration revisions cover the robot (including optional devices), calibration, optional Pedro calibration, effective Pedro runtime settings for that target, limits, and export target. Device settings and mounts do not change the drivetrain calibration basis. Route command values and ordering change the project revision without changing the configuration revision. Canonical JSON sorts object keys and preserves array order.

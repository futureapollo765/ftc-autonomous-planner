# Custom devices and mechanism actions

Use **Robot inspector → Custom devices** to configure mechanisms and
**Autonomous route → + Device action** to operate them. Supported devices do
not require edits to Java source: configuration and route commands are saved in
the project and included in either Pedro or Road Runner exports. The devices
still need matching names and hardware types in the Robot Controller's robot
configuration.

## Supported devices

| Preset or device | Control | Typical applications |
| --- | --- | --- |
| Intake / Custom motor | Motor power | Intakes, rollers, conveyors and other open-loop motors |
| Flywheel / motor in Velocity mode | Encoder-controlled RPM | Flywheels and other motors needing a commanded speed |
| Positional servo | Logical position from 0 to 1 | Claws, gates, latches and feed mechanisms |
| Continuous servo | Signed power | Feeders, rollers and continuous-rotation mechanisms |

Intake and Flywheel are starting configurations for the generic motor type.
Labels can be changed freely, and motor control can switch between power and
velocity. Add each actuator separately for mechanisms with multiple motors or
servos. Consecutive actions retain their order; they do not provide a hardware
synchronization guarantee.

## Configure visually

1. Choose a **Device preset**, then **Add device**. New devices are disabled and
   have no hardware-map name. The editor does not guess a port or enable an
   output from a preset.
2. Set the label, exact **Device hardware-map name**, and direction. Configure
   the same name in the Robot Controller. The device's stable identifier keeps
   route references intact when its label changes.
3. Place the D marker on the chassis: drag it, choose **Place device on chassis**
   and click, or enter its offset and orientation. Offsets are relative to the
   pose origin, with +x forward and +y left. Orientation is counterclockwise
   from +x. This placement is a visual reference; it does not change motor
   direction, servo range, drivetrain localization or collision geometry.
4. Enter the device's control settings, then select **Enable device**. Resolve
   any validation messages before export. Disabled definitions remain in the
   project, but the exported code does not bind or command them.

Power motors and continuous servos have a maximum absolute power. The action
editor displays power as a percentage; the project and FTC runtime use -1 to
+1. For example, 50% is stored as `0.5`. Negative values reverse the commanded
direction relative to the configured device direction. Motors also expose
Brake or Float behavior when power is zero.

Velocity motors require **Decoded counts per mechanism rev** and **Maximum
speed (RPM)**. Counts refer to the controlled mechanism shaft and include
gearing, not just the encoder motor's nominal counts. The runtime converts
`ticksPerSecond = RPM × countsPerRevolution / 60`. Commands are checked against
the positive maximum RPM in either direction. They use FTC's encoder velocity
mode; they do not use Road Runner or Pedro drive gains.

Leave **Use custom velocity PIDF** off to retain the configured motor's
controller coefficients. Enabling it exposes P, I, D and F in the FTC motor
controller's native ticks-per-second velocity-loop units. These coefficients
must be tuned for the actual motor, gearing and load; the editor does not
derive them from the maximum RPM.

Positional servos expose minimum and maximum logical positions in the 0–1
range after the configured direction. Measure the mechanism's usable travel;
these values are not physical degrees. **Use stop position** optionally selects
a position to command on a Stop action or after the route ends. If unset, the
servo holds its last commanded position. No position is commanded before Start.

## Add actions to the route

Select the preceding step, then choose **+ Device action**. With no selected
step, the action is inserted at the beginning. Choose the device, command and
target in the step editor. **Move earlier** and **Move later** reorder steps;
Undo and Redo include device definitions, placement, actions and ordering.

A device action is instantaneous in the planner: after the preceding motion
step finishes, the runtime applies the command and continues. Completion follows
the selected backend's rules; a Road Runner timed trajectory can finish with
physical tracking error. The setting
remains active during later driving, turns and waits until another command for
that device or route cleanup. Device actions end the current moving path block
in both backends. Putting a command between two moves therefore introduces a
stop boundary; it is not a displacement marker that fires while the robot
crosses a point.

For a flywheel, insert **Set speed**, then a **Wait** for the intended spin-up
interval before feeding. For an intake, set power before a collection move and
insert **Stop / stop position** afterward. A speed command does not wait for
measured RPM, and a servo command does not wait for travel completion. A Wait
specifies elapsed time, not proof that the mechanism is ready. Use measured
timing and validate the sequence on the robot.

Removing a device leaves its referenced actions visible with validation errors
so they can be reassigned or deleted. Changing a motor's control mode also
requires matching its route commands. References to missing or disabled
devices, incompatible commands and targets beyond configured limits block
preview/export rather than being silently ignored.

## Preview and export

**Planned device commands** follows the timeline and shows each enabled device's
latest commanded state. At completion it shows the generated cleanup behavior.
The editor has no live hardware connection and does not model motor speed,
servo travel, load, spin-up, mechanism collisions or sensor feedback. Pedro's
route time remains estimated; mechanism state displays do not make that timing
a physical simulation.

Both backends include the same generated `PlannedDevices.java` when at least
one device is enabled:

| Export | Without enabled devices | With enabled devices |
| --- | --- | --- |
| Pedro | 10 files, including 6 Java sources | 11 files, including 7 Java sources |
| Road Runner | 9 files, including 5 Java sources | 10 files, including 6 Java sources |

Enabled devices bind during initialization, with motor and continuous-servo
outputs zeroed. Route commands are gated until Start. The controller checks
device type, command compatibility and configured bounds again at runtime.
On normal completion, Stop, interruption or failure, cleanup attempts to zero
each owned motor and continuous servo independently, even if another device
rejects a cleanup call. An explicitly configured servo stop position is applied
only after Start. Initialization failure does not move positional servos.

## Hardware ownership and odometry

An enabled mechanism must have a unique hardware-map name, separate from the
four drive motors, IMU, active odometry encoders and other enabled mechanisms.
Runtime checks also reject different names that resolve to the same hardware
object, before that alias can be configured as a mechanism. Disabled devices
can retain unfinished names because they are not bound.

These rules leave tracking-wheel offset compensation intact. Device placement
and settings do not alter the localization equations or the drive calibration
basis. The existing option to connect a passive tracking encoder to a drive
motor's encoder input remains supported; that is different from assigning a
custom powered mechanism to an active odometry device. Physical changes in
mass, balance or load can still require new drive measurements.

## Scope

This feature supports the FTC motor, positional-servo and continuous-servo
interfaces described above. It does not provide lift homing, motor position
control, limit-switch interlocks, measured-speed waits, general sensor feedback,
custom device communication protocols or arbitrary scripts. Those behaviors
need a dedicated future adapter or separately authored robot code. Export and
software tests establish command generation and lifecycle behavior, not the
physical suitability of a mechanism configuration.

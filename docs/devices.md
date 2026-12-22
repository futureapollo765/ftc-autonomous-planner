# Custom devices and mechanism actions

Use **Robot inspector → Hardware → Mechanisms** to configure mechanisms and
**Place device action** above the field to operate them while driving. Supported devices do
not require edits to Java source: configuration and route commands are saved in
the project and included in either Pedro or Road Runner exports. The devices
still need matching names and hardware types in the Robot Controller's robot
configuration.

## Actuator groups

In **Robot inspector → Hardware → Actuator groups**, add a group, name it, and
select its enabled devices. The group takes a normalized input from −100% to
+100%. For a motor or continuous servo, choose a signed fraction of maximum
power. For a velocity motor, choose a signed fraction of maximum RPM. For
example, a 50% group input and a scale of −0.5 on a power device limited to
0.8 produce −0.2 logical power. Hardware direction still applies.

For a positional servo, enter the positions corresponding to −100% and +100%
group input within the configured travel range. Intermediate inputs interpolate
between the endpoints. Zero input commands the midpoint. A group Stop applies
the device’s configured stop position, or holds the last target if unset.

Select the group under **Action device** for a route step or moving path action.
One power or stop command updates all members in the same callback. The preview
shows each device’s resulting target. A later individual or group command
overrides only the members it addresses. The exported Java accepts the same
group ID through `devices.apply(groupId, "power", power)` and
`devices.apply(groupId, "stop", 0)`. A partial hardware failure invokes
the controller’s shutdown for all owned outputs.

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

1. Choose a preset button (**+ Intake**, **+ Flywheel**, **+ Servo**, **+ CR servo**
   or **+ Motor**). New devices are disabled and have no hardware-map name. The
   editor does not guess a port or enable an output from a preset. While a
   device is disabled, its panel lists the settings still needed before it can
   be enabled. Each device row also has an enable switch.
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

## Place actions along a path

1. Choose **Place device action** above the field, then click the desired point
   on a line or curve. A purple diamond marks the new action; choose its device,
   command and target in **Device action on path**.
2. Drag the diamond along the path, including onto another move. Its short stem
   points to the trigger position; the handle sits above it so endpoints remain
   editable. Actions at the same point stack separately.
3. Use **Attached move** and **Position along move (%)** for precise placement.
   The percentage measures distance along that individual move: 0% is its start,
   100% its end. It is not a percentage of elapsed time or a Bezier parameter.
   After selecting an action and focusing the field, arrow keys adjust it by
   1%, Shift+arrow by 5%, and Home/End select 0%/100%. Escape cancels placement
   or an unfinished drag.

The action stays attached when the curve changes or its step is reordered.
Dragging commits once on release, so one Undo restores the previous position.
Select actions from the sequence list or their diamonds; **Delete path action**
removes the selected marker. Saving and reopening preserves each marker.
If preview is unavailable, the editor shows an approximate curve for placement
and labels it; a fresh preview uses the backend's actual geometry.

Path actions run once without adding a stop, wait or new motion block. For
example, place intake power near a collection path's start, flywheel RPM earlier
on the approach to a shooting location, and intake Stop at the collection end.
Outputs latch until another command or route cleanup. Same-position actions
retain their saved order. At a join, the preceding move's 100% actions run
before the following move's 0% actions. Commands do not wait for measured motor
speed or servo travel; allow measured spin-up time before feeding.

## Standalone actions and waits

Select the preceding step, then choose **+ Device action**. With no selected
step, the action is inserted at the beginning. Choose the device, command and
target in the step editor. **Move earlier** and **Move later** reorder steps;
Undo and Redo include device definitions, placement, actions and ordering.

A device action is instantaneous in the planner: after the preceding motion
step finishes, the runtime applies the command and continues. Completion follows
the selected backend's rules; a Road Runner timed trajectory can finish with
physical tracking error. The setting
remains active during later driving, turns and waits until another command for
that device or route cleanup. Standalone steps end the current moving path
block in both backends. To run an existing standalone action during driving,
select it, choose **Place on path instead**, and click its trigger position.
This preserves its device and command, attaches a new marker, and removes the
standalone step in one undoable edit.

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

Pedro markers follow the robot follower's current segment and curve progress,
polled after each successful update. Distance fractions are converted using
256 sampled intervals of the real Pedro curve. Foresight may skip ahead to
the next segment to maintain momentum; remaining actions on the previous
segment run at that transition. A final endpoint action follows Pedro's
completion rules. Position-sensitive actions should allow for tracking error
and path skipping and be checked on the robot.

Road Runner uses native `afterDisp` actions alongside its continuous trajectory.
The offset uses each move's real Road Runner arc length. Its trigger follows
commanded trajectory displacement and timing, rather than measured arrival at
a field point. Both backends dispatch each marker once and preserve boundary
ordering. Stop, interruption or command failure prevents subsequent output
commands; Pedro also stops marker dispatch on motion timeout.

Pedro setups always include `PlannedDevices.java` so new routes can use the
shared runner. Road Runner includes it when a device is enabled. The totals
below include the [license](../LICENSE) file in each full export.

| Export | Without enabled devices | With enabled devices |
| --- | --- | --- |
| Pedro | 22 files, including 17 Java sources | 22 files, including 17 Java sources |
| Road Runner | 10 files, including 5 Java sources | 11 files, including 6 Java sources |

Enabled devices bind during initialization, with motor and continuous-servo
outputs zeroed. Route commands are gated until Start. The controller checks
device type, command compatibility and configured bounds again at runtime.
On normal completion, Stop, interruption or failure, cleanup attempts to zero
each owned motor and continuous servo independently, even if another device
rejects a cleanup call. An explicitly configured servo stop position is applied
only after Start. Initialization failure does not move positional servos.

## Hardware ownership and odometry

Each powered output has one owner. A passive tracking encoder can plug into
the encoder connector of a REV channel whose power socket runs a drive motor
or a mechanism in **Power** mode. Configure the motor once on the Robot
Controller. In the planner, give the mechanism and the pod's encoder source
the same hardware-map name, hub and port. The pod can keep a descriptive label
such as `parallel` and uses its own scale, offset and encoder direction.

Each pod requires a separate encoder input. A mechanism in **Velocity** mode
uses its input to measure its own shaft speed. Two powered devices assigned to
the same output, conflicting hardware names on one channel, or two pods on one
encoder input produce a configuration error.

## Scope

This feature supports the FTC motor, positional-servo and continuous-servo
interfaces described above. It does not provide lift homing, motor position
control, limit-switch interlocks, measured-speed waits, general sensor feedback,
custom device communication protocols or arbitrary scripts. Those behaviors
need a dedicated future adapter or separately authored robot code. Export and
software tests establish command generation and lifecycle behavior, not the
physical suitability of a mechanism configuration.

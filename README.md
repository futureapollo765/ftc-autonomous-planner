# FTC Autonomous Planner

An online and local React/TypeScript editor, plus a Node CLI, for configuring a four-motor mecanum
robot, creating autonomous routes, previewing them with Pedro Pathing or Road
Runner, and exporting Java for an FTC Robot Controller project.

New sessions open a **BIOBUZZ 2026–27 route using Pedro Pathing 3.0.2**. Create
cubic Bezier curves with draggable control points, join moves into a continuous
path, and configure tracking wheels with automatic offset compensation. Existing
Road Runner projects remain supported through the motion-library selector.
The robot inspector also configures intakes, flywheels and generic motor/servo
devices visually. Place and drag device-action diamonds along the path to run
mechanisms while driving, with matching preview and both Java exporters.
Group motors and servos under one actuator command. Give power or velocity
outputs a signed scale and positional servos their own travel endpoints. Each
straight move, spline and Bézier can use its own speed limit or target travel
time. **Wait after arrival** inserts an editable stop at that waypoint.

The versioned project file is authoritative. The editor, preview worker and Java
export use the same resolved route. The starter uses assumed tuning. Open a
local project or configure the hardware and tuning for your robot in the inspector.

## Use online

Open [FTC Autonomous Planner](https://futureapollo765.github.io/ftc-autonomous-planner/)
in a modern browser. No installation, account or Java runtime is needed.
**Save project** downloads a portable file; **Open project** restores it.
The browser also keeps a recoverable local draft. Projects are not uploaded,
and clearing site data removes the draft, so keep downloaded backups.
For Pedro, enter a **Program title** and click **Export Pedro route (.java)**.
Copy the downloaded file beside `PlannedPedroAuto.java` in TeamCode, build and
upload. The Driver Station lists it under the entered title. For example,
**Blue Hive** produces `BlueHive.java` and the menu entry **Blue Hive**.
Use **Export full robot setup** to install the shared runtime the first time,
change hardware bindings, or update the runtime. Road Runner uses **Export Java**.

Online playback uses sampled geometry and estimated timing. Use the local
edition for real-library preview and Road Runner commanded timing. Both editions
use the same project format and pinned robot libraries in their exports.
See [hosting and file-saving details](docs/hosting.md) for GitHub Pages requirements.

## License and generated robot code

The [FTC Autonomous Planner License 1.0](LICENSE) is a custom BSD 3-Clause
variant with an Anthropic and Claude exclusion. Subject to that exclusion,
you can use, modify, compile and redistribute the planner and its code in
Pedro Pathing and Road Runner exports, including for competition and
commercial use. You can keep your modifications private.

Every exported Java file carries the full license at the end. Full setups
and ZIPs also include a separate `LICENSE` file. Keep the notice, terms and
disclaimer when redistributing source. Include them in the documentation
or other materials accompanying distributed binaries. Endorsement using
the copyright holder's or contributors' names requires written permission.

Teams keep their rights in their routes, settings, calibration data and
independent code. Pedro Pathing, Road Runner, the FTC SDK and other
dependencies keep their own licenses. See the [browser component notices](apps/editor/public/THIRD_PARTY_NOTICES.txt).

## Install and launch locally

Requirements: Git, Node 22.12+ (or Node 20.19+), npm, and JDK 17+ for preview.
JDK 21 is recommended for the Android compile fixtures. Initial installation
and JVM dependency download need network access.

```sh
git clone https://github.com/futureapollo765/ftc-autonomous-planner.git
cd ftc-autonomous-planner
npm ci
npm run dev
```

Open <http://127.0.0.1:5173>. To start with a saved project:

```sh
npm run planner -- open examples/biobuzz-pedro.ftcplan.json
```

For a production editor build, run `npm run build` followed by `npm start`.
Both launch modes include the local Node bridge and the selected JVM worker.
Set `JAVA_HOME` if the default Java is unsuitable. The bridge binds to loopback.

For static hosting, run `npm run build:pages`; `npm run preview:pages` serves that
build locally at `http://127.0.0.1:4173/ftc-autonomous-planner/`. Only `dist/` is
published. The GitHub Actions workflow rebuilds and deploys it after pushes to `main`.

## Use the editor

1. Open **Robot inspector**. It has four sections: **Hardware**, **Drivetrain**,
   **Localization** and **Tuning**. **Hardware** lists every hardware-map name
   (drive motors, IMU, odometry encoders and mechanisms) in one editable table;
   **Copy list** copies it for checking the Robot Controller configuration.
   Under **Drivetrain**, configure the chassis, four wheel positions and rollers,
   motor directions and encoder directions. Click a wheel in the diagram to
   select it. The diagram and ideal wheel/encoder signs follow the project.
2. Under **Localization**, set the IMU mounting, then add each odometry wheel's offset from the pose origin,
   rolling direction, diameter, decoded counts per wheel revolution,
   hardware-map name and encoder direction. Select **Tracking wheels and IMU**
   to use them. The localizer compensates rotational travel automatically.
3. Under **Tuning**, review **Pedro tuning** independently of Road Runner calibration. Set the
   measured speeds, natural deceleration, feedback, feedforward, braking and
   completion parameters, then record their provenance. Robot geometry and
   localization changes make prior tuning stale. In drive-encoder mode, also
   review the forward and lateral encoder scales under **Motion limits and drive scales**.
4. In **Autonomous route**, choose the motion library and set the starting pose.
   Use **+ Bezier** for a cubic curve. Select a curve to drag its square **C1/C2**
   handles or enter coordinates. Moving an endpoint carries its attached
   handles. Choose **Constant**, **Linear**, or **Tangent** heading interpolation.
   **Smooth join** aligns the selected curve's initial tangent with the preceding
   move; it does not guarantee curvature continuity or physical tracking.
5. Under **Robot inspector → Hardware → Mechanisms**, add an Intake, Flywheel,
   Servo, CR servo or Motor. Set its hardware
   name, direction, limits and control settings; place its D marker on the
   chassis. New devices stay disabled until configured and enabled; a checklist
   shows what is still missing. Matching names still need to be configured in
   the Robot Controller.
6. Add lines, relative turns and waits as needed. Lines hold heading. Turns keep
   their signed angle, including full revolutions. Adjacent Pedro moves export
   as one `CompoundPath`; turns, waits and standalone device steps end that block.
   Choose **Place device action** above the field and click a path. Set motor
   power, flywheel RPM or servo position, then drag the purple diamond to where
   it should run. **Position along move (%)** provides precise distance-based
   placement. Markers keep the path continuous. Commands remain active until
   changed or stopped. **+ Device action** still inserts a standalone step;
   **Place on path instead** converts one into a marker. Start a flywheel early
   enough to spin up before feeding; preview does not measure readiness.
7. Play or scrub the preview. Pedro samples come from the real Pedro curve
   library, but its **playback timing is estimated**: the desktop preview is not
   a simulation of the feedback follower. Road Runner retains its trajectory
   preview. Dashed geometric paths remain editable while a worker is compiling
   or unavailable. **Planned device commands** shows commanded states, without
   live hardware feedback or mechanism physics.
8. Save/Open readable project files, or use Undo/Redo for configuration and
   route changes. Save before closing the page. **Export Pedro route (.java)** downloads one autonomous program.
   The full Pedro setup and the Road Runner ZIP include the shared sources,
   project, resolved route, manifest, license and integration guide. The **Problems** bar at the bottom of the window shows
   whether the project is ready to export. Expand it to see errors (which block
   export) and warnings, grouped by area; **Go to** opens the setting that needs
   attention. The same messages appear next to the affected fields, and the
   section tabs and route steps show error/warning counts.

See [the custom-device guide](docs/devices.md) for RPM/encoder units, optional
velocity PIDF, servo ranges and stop positions, hardware ownership, action
timing, and limitations. Supported device configuration needs no Java editing.

Choose **BIOBUZZ 2026–27 schematic** or **Plain grid** under **Field & display**.
The season map is a nominal reference, with no automatic obstacle avoidance or
collision detection. Review physical clearance before running a route. Its
source dimensions, accuracy limits and asset provenance are documented in
[the field-map guide](docs/field-map.md).

Field coordinates are centered, +X right, +Y up, with positive counterclockwise
heading from +X. Body +x is forward and +y is left. Storage uses inches, radians
and seconds; display units can be changed. The online Pedro visualizer's corner
coordinates require an explicit +72 inch translation on each axis for a
144-inch field. Generated robot code keeps the centered coordinates.

## CLI

```sh
npm run planner -- validate examples/biobuzz-pedro.ftcplan.json
npm run planner -- preview examples/biobuzz-pedro.ftcplan.json out/pedro-preview.json
npm run planner -- export examples/biobuzz-pedro.ftcplan.json out/programs
npm run planner -- export-setup examples/biobuzz-pedro.ftcplan.json out/pedro-setup
```

The project's `exportTarget` selects the backend. For Road Runner, use
`examples/mecanum.ftcplan.json`. Validation defaults to export readiness and
exits nonzero on errors; optional final arguments `project` or `preview` select
a narrower purpose. Preview includes sampled poses, operation boundaries,
duration and revision hashes; Pedro results also mark their timing as estimated.
Pedro `export` writes a titled Java file in the destination directory. Re-export
the same program there to update its generated file. Pass
`--setup-manifest path/to/manifest.json` to check the selected robot setup.
Pedro `export-setup` and Road Runner `export` require a new directory for the
full bundle.

Switching a legacy spline to Pedro approximates its endpoint tangents with cubic
controls a third of the chord length away; it is not the original Road Runner
spline. Explicit Bezier steps require Pedro and produce a validation error if
Road Runner is selected. See [Pedro compatibility](docs/pedro.md).

## Verification and integration

```sh
npm test
npm run build
npm run test:browser
node jvm/pedro-worker/worker.mjs < jvm/pedro-worker/proof-request.json
node jvm/pedro-worker/worker.mjs verify out/pedro-autonomous/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/ftcplan/PlannedPedroRoute.java < out/pedro-autonomous/resolved-motion.json
```

Browser tests use an installed Google Chrome by default. Set `FTC_PLAN_CHROME`
for another compatible Chromium executable, or install Playwright Chromium
with `npx playwright install chromium`. Worker checks compile and execute the
generated route against its pinned library and compare the resulting geometry.

For the Pedro Android compile, install Android SDK Platform 30 and Build Tools 35.0.0.

```sh
export ANDROID_HOME=/absolute/path/to/android-sdk
node fixtures/pedro/check.mjs out/pedro-autonomous
```

The Pedro fixture builds generated Java against stock **FTC SDK 12.0.0**,
**Pedro core/revhub 3.0.2** and **FTC Dashboard 0.6.0**. The acceptance check
exports a synthetic project from both the CLI and a browser, compiles each export in its own
clean TeamCode, and exercises startup, heading, and route parity. See the
[fixture guide](fixtures/pedro/README.md) and [preview worker guide](jvm/pedro-worker/README.md).

The Road Runner backend remains pinned to core/actions **1.0.1** and FTC adapter
**0.1.25**. Its Android check is `node fixtures/ftc/check.mjs <export-directory>`;
its worker and verification command are under `jvm/roadrunner-worker`. See
[the Road Runner fixture guide](fixtures/ftc/README.md),
[architecture](docs/architecture.md), and [project format](docs/project-format.md).

## Supported robot and limits

Executable support is four equal-diameter mecanum wheels in an axis-aligned
rectangle, standard rollers, a pose origin at their center, a universal IMU,
and either drive encoders or two or more tracking wheels. Tracking-wheel
positions and rolling orientations may vary; the orientations must span both
translation axes. Each wheel has its own scale and direction. Offset
compensation applies to both pose and body velocity in both exported backends.
Hardware-map names bind devices. To share a motor channel between a power-mode
mechanism and a passive tracking encoder, enter the same hardware-map name, hub
and port for both. [Hardware ownership and odometry](docs/devices.md#hardware-ownership-and-odometry)

Pedro uses a custom implementation of its `Localizer` interface, preserving
these settings instead of forcing arbitrary wheel layouts into a fixed two- or
three-wheel adapter. Physical dimensions, encoder scales and follower tuning
remain distinct. The [Pedro guide](docs/pedro.md) explains compatibility,
continuity, heading, timing and tuning limits.

Motor power/velocity, positional servos and continuous servos are supported in
both exports. Motors and continuous servos stop at completion or failure;
positional servos hold their last position unless a stop position is configured.
Lift homing, sensor-feedback actions, custom communication protocols, arbitrary
scripts, automatic route search, other drivetrains and direct adapters for
odometry devices such as Pinpoint or OTOS are not implemented. Software
checks establish geometry and build compatibility; they do not verify actual
wiring, wheel slip, calibration or robot tracking.

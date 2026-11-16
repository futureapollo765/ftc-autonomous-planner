# FTC Autonomous Planner

A local React/TypeScript editor and shared Node CLI for configuring a four-motor mecanum robot, planning a drivetrain-only autonomous route, sampling real Road Runner motion, and exporting Java into a pinned FTC quickstart.

The versioned project file is authoritative. The inspector edits that file's model, the motion resolver creates the builder operations, and the JVM worker and Java generator consume those same operations. The example calibration is explicitly assumed.

## Install and launch

Requirements are Git, Node 22.12+ (or Node 20.19+), npm, and JDK 17+ for preview. The verified environment used Node 26.11.1, npm 11.20.0, and JDK 21.0.2. JDK 21 is recommended for the Android fixture. Initial installation and JVM dependency download need network access.

```sh
git clone https://github.com/futureapollo765/ftc-autonomous-planner.git
cd ftc-autonomous-planner
git switch main
npm ci
npm run dev
```

Open <http://127.0.0.1:5173>. To open a saved project directly, use the CLI launch command instead of `npm run dev`.

```sh
npm run planner -- open examples/mecanum.ftcplan.json
```

For a production editor build, run `npm run build` followed by `npm start`. Both launch modes include the local Node bridge and real JVM trajectory worker. Set `JAVA_HOME` if the default Java is unsuitable. The bridge binds to loopback.

## Use the editor

1. Open **Robot inspector**. Edit body and wheel dimensions, wheel roles and rollers, motor hardware-map names and directions, encoder directions and counts, and orthogonal IMU mounting faces. The diagram and ideal wheel/encoder signs follow the current project.
2. Under **Odometry wheels**, add wheels and edit their position relative to the pose origin, rolling orientation, diameter, decoded counts per wheel revolution, hardware-map name, and encoder direction. Select **Tracking wheels and IMU** to use them for localization. The signed rotational offset is computed automatically.
3. Enter calibrated drive values under **Motion and calibration**. Empty values mean unknown. Geometry or hardware changes mark existing calibration stale. After reviewing values, record them as assumed or measured.
4. Open **Autonomous route**. Set the start pose, add lines, signed turns, and waits. Drag a field point or choose **Place line on field** to enter a line endpoint. Lines hold robot heading. A relative turn retains angles beyond a full revolution.
5. The dashed geometric preview appears during edits. The matching Road Runner result replaces it after compilation. Use Play, Pause, and the timeline to inspect commanded motion.
6. Use Save project and Open project for readable `project.ftcplan.json` files. Undo and Redo cover configuration and route changes, including file loading. Save before closing the page.
7. Export Java downloads nine files as a ZIP. Resolve listed export errors first. The bundle contains the project, resolved motion, manifest, integration guide, and five Java sources in a dedicated `ftcplan` package.

The field reference has its origin at the center, +X right, +Y up, and positive counterclockwise heading. The chassis front is body +x and its left is body +y. Display units can be changed under Field & display. Project storage uses inches, radians, and seconds. Very dense grids display every Nth grid line to retain responsiveness.

## CLI commands

```sh
npm run planner -- validate examples/mecanum.ftcplan.json
npm run planner -- preview examples/mecanum.ftcplan.json out/preview.json
npm run planner -- export examples/mecanum.ftcplan.json out/autonomous
```

Validation defaults to export readiness and exits nonzero on errors. Optional final arguments `project` or `preview` select a narrower validation purpose. Preview emits sampled poses, phase boundaries, duration, and project/configuration revision hashes. Export requires a new destination directory to prevent mixing bundles from different project revisions. Identical project data and pins produce identical generated content.

## Verification

```sh
npm test
npm run build
npm run test:browser
node jvm/roadrunner-worker/worker.mjs < jvm/roadrunner-worker/proof-request.json
node jvm/roadrunner-worker/worker.mjs verify out/autonomous/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/ftcplan/PlannedRoute.java < out/autonomous/resolved-motion.json
```

The browser tests use an installed Google Chrome by default. Set `FTC_PLAN_CHROME` for another compatible Chromium executable, or install the Playwright Chromium build with `npx playwright install chromium`. The unit suite includes live JVM compilation and execution of generated route code with sample-by-sample comparison against the worker.

For a real Android compile, install Android SDK Platform 30 and Build Tools 34.0.0, then run the fixture. The fixture fetches the pinned template into a temporary checkout and verifies that all five generated classes compile.

```sh
export ANDROID_HOME=/absolute/path/to/android-sdk
node fixtures/ftc/check.mjs out/autonomous
```

The pins are Road Runner core/actions 1.0.1, FTC adapter 0.1.25, FTC SDK 11.0.0, Dashboard 0.5.1, Gradle 8.9, Android Gradle Plugin 8.7.0, and quickstart commit `6e63a7792e9bb6958798bf46fc03d84765b50c51`. See [the fixture guide](fixtures/ftc/README.md), [architecture decision](docs/architecture.md), and [project contract](docs/project-format.md) for complete units, pin hashes, official sources, and integration details.

## Current scope and next milestone

Executable support is four equal-diameter mecanum wheels in an axis-aligned rectangle, a pose origin at their center, standard roller placement, a universal IMU, and either drive encoders or two or more tracking wheels. Tracking-wheel rolling directions must span both body axes. Positions and orientations can be arbitrary within that constraint. Physical dimensions and calibrated effective parameters are separate. Hub and port fields are wiring notes. Runtime bindings use hardware-map names.

Spline steps are supported in the schema, worker, and Java generator, with numeric editing when loaded. Interactive spline handles are a follow-up. Tracking-wheel localization automatically compensates position and velocity for wheel offsets from the pose origin. The generated localizer supports arbitrary wheel orientations and per-wheel encoder scales, and uses the IMU for heading. Unsupported schema versions, actions, and configurations produce validation errors.

The next milestone is interactive spline authoring with tangent handles, constrained endpoint editing, and the same backend/export parity tests. Additional drivetrains, localization adapters, Pedro, typed mechanism actions, automatic route search, and desktop packaging remain on the roadmap.

Software checks establish build and commanded-trajectory agreement. Calibration quality, wheel wiring, IMU mounting, mechanical motion, and physical tracking still require robot validation.

# Initial implementation verification

Verified on November 16, 2026 with Node 26.11.1, npm 11.20.0, JDK 21.0.2 and Chrome 157 on macOS.

- `npm test` passed all 21 tests. Coverage includes units and frames, explicit turns and heading wrap, independent motor/encoder signs, deterministic serialization and exports, calibration invalidation, unsupported configurations, UTF-8 bridge requests, stale revisions, and real generated Java/worker parity.
- `npm run build` passed TypeScript validation and the Vite production build.
- `npm run test:browser` passed four Chromium scenarios. These exercised the robot inspector and sign controls, invalid IMU mounting, calibration staleness, field dragging and point placement at desktop and compact widths, route editing, undo/redo, playback/pause/scrubbing, project download/reload, and the eight-file export archive. A held older worker HTTP response was released after a newer result to verify stale-result rejection. Rendered screenshots were inspected.
- The desktop proof used actual Road Runner core/actions 1.0.1. Its line/spline/turn/wait sequence generated 470 samples across five action phases over 11.68415386181009 commanded seconds. Generated Java was compiled with Java 8 source compatibility and matched the worker's sampled positions, headings and timing.
- CLI export validation of the checked-in example returned the expected assumed-calibration warning and no errors. Preview and export both completed. The example route generated 288 samples over 7.164213562373094 seconds. Repeated exports were byte-identical, including after object-key reordering and signed-zero save/load.
- The pinned Android fixture compiled all four generated Java classes with `:TeamCode:compileDebugJavaWithJavac`. The final bundle also passed `:TeamCode:assembleDebug` in a temporary checkout of the same pinned quickstart. The fixture checked class outputs explicitly.

The verification machine's normal Android SDK lacked Build Tools 34.0.0. Verification used an isolated temporary SDK and Gradle cache. For reproduction, install the packages in the fixture guide and set `ANDROID_HOME` to that SDK.

Chrome required an approved launch outside the shell sandbox after a sandboxed launch aborted. Java emitted Java 8 source deprecation warnings. Android emitted upstream SDK XML/metrics warnings. These checks completed successfully.

The software verification covers commanded trajectory consistency, generated compilation, and editor behavior. Motor wiring, encoder hardware polarity, calibration values, IMU mounting and physical tracking require robot testing. The example values are assumptions. The initial checkpoint used the mecanum/drive-encoder/IMU profile. Tracking-wheel support was added in the verification update below. Interactive spline handles remain follow-up work.


## Tracking-wheel update

The inspector now supports manually added odometry wheels with editable pose-relative offsets, rolling angle, wheel diameter, decoded wheel counts, encoder polarity, and hardware-map binding. It displays the automatically derived rotational offset and wheel scale. The executable localizer supports two or more wheels with independent rolling directions and IMU heading. Legacy two-pod project files use the same compensation with exactly two wheels.

- All 30 automated tests passed. Synthetic displacement and velocity tests cover pure rotations, translations, mixed motion, arbitrary wheel angles, unequal scales, reversed encoders, shifted pose origins, redundant wheels, and degenerate layouts. The emitted Java math and configuration compile and execute against the same synthetic cases.
- All six Chrome scenarios passed, including manual pod creation, live offset derivation, parallel-direction validation, add/remove with undo/redo, save/load, active tracking-wheel preview, and the nine-file Java archive. The diagram and editing fields were visually inspected.
- TypeScript and production build passed. Both tracking-wheel and drive-encoder bundles compiled all five generated Java classes in the pinned Android FTC fixture.

Tests establish software compensation and generated-code compilation. Wheel placement measurements, encoder scaling/polarity, IMU mounting, and physical tracking still require robot validation.

## Pedro and BIOBUZZ update

Verified November 16, 2026 with the same Node, JDK and Chrome environment above.

- All **50 automated tests** passed. They cover both library backends, deterministic project/export content, Bezier continuity and heading modes, full turns, valid closed curves, cusp rejection (including converted legacy splines), and independent Pedro tuning. Generated Pedro Java is compiled with Java 8 compatibility and sampled against the real core 3.0.2 library; positions, headings, timestamps and operation boundaries match the desktop worker.
- The generated Pedro localizer passed deterministic hardware-double tests with the actual Pedro core library. Cases include drive encoders, three differently angled tracking wheels, per-wheel scales and signs, shifted chassis coordinates, SDK motor direction, encoder overflow, IMU heading wrap, pure rotation, combined motion, pose integration, velocity compensation, reset and invalid sensor readings.
- All **nine Chrome scenarios** passed. Coverage includes the default BIOBUZZ/Pedro project, numeric and draggable Bezier controls, attached endpoint handles, smoothing, linear headings, full turns/waits, playback, save/load, ten-file Pedro export, calibration review and custom odometry. Geometric editing also works when the preview service is unavailable. Legacy Road Runner workflows remain covered. The Pedro route layout was checked at 320, 768, 1024 and 1440 pixels; rendered field and robot-inspector screenshots were inspected. Startup and preview requests remained local.
- TypeScript validation and the Vite production build passed. Both the drive-encoder and three-tracking-wheel Pedro exports compiled **all six generated Java classes** through the real FTC Android fixture, using Pedro core/revhub 3.0.2 and FTC SDK 11.0.0. The final fixture runs completed successfully in 27 and 30 seconds.
- Gitleaks reported no secrets in the prepared files. A targeted scan of tracked and new source files found no local user/device identifiers or home-directory paths. Generated bundles and test artifacts remain ignored.

Pedro preview timing is estimated from geometry and nominal speed limits. These checks establish library/API compatibility and software offset compensation; physical tuning, encoder wiring, slip, field clearance and actual robot tracking remain unverified. The independently drawn BIOBUZZ map is a nominal planning reference and has no collision or scoring simulation. Some S-shaped curves expose a Pedro internal arc-length approximation discrepancy; the preview warns about its effect on runtime braking and heading progression. Review those curves or split them before robot use.

## Visual mechanism configuration update

Verified November 16, 2026. Custom devices now include power and velocity motors, positional servos and continuous servos, with visual intake/flywheel presets and chassis placement. Device commands are included in both backends.

- All **63 automated tests** passed. Added checks cover disabled drafts, stable references after deletion, independent drivetrain calibration, hardware-name conflicts, command modes/ranges, servo stop settings, path boundaries, and command-only routes. Real generated Java parity now compares device values, order and timestamps as well as motion; a deliberately altered mechanism target is rejected by the verifier.
- Generated `PlannedDevices.java` passed hardware-double tests for RPM conversion, controller setup, Start gating, runtime bounds, disabled outputs, drive/pod/duplicate identity aliases, partial initialization failure, idempotent cleanup and independent shutdown when another controller rejects a cleanup call. Positional servos receive no target before Start and use a stop position only when configured.
- All **12 Chrome scenarios** passed across legacy and new workflows. New coverage includes visual intake/flywheel and servo configuration, PIDF editing, dragging and keyboard placement, undo, route insertion/reordering, spin-up waits, latched command display, final cleanup display, project save/load, both Java bundles, and visible missing-device references. Layouts were checked at 320, 768, 1024 and 1440 pixels; screenshots were inspected. The final-timestamp check caught and fixed range-control decimal rounding that could hide completion state.
- TypeScript validation and the production build passed. Mixed-device bundles compiled through the real FTC SDK 11.0.0 Android fixtures: **seven Pedro classes** and **six Road Runner classes**, including the shared mechanism controller. The fixture runs completed successfully in 23 and 28 seconds. Projects without enabled devices retain the earlier bundle sizes.
- A scan of publishable source files found no credentials or local personal/device identifiers. Browser traces and other generated artifacts remain ignored.

This verifies configuration, scheduling, code generation and software lifecycle behavior. Mechanism dynamics, measured flywheel readiness, servo travel, motor polarity and physical clearances still require robot checks. The UI shows planned commands, not hardware feedback; this version does not add homing, sensor interlocks or custom hardware protocols.

## Device actions along moving paths

Verified November 16, 2026. Users can place, drag and edit device actions on individual moves without adding a motion boundary. Existing standalone actions can be converted visually in one undoable edit.

- All **80 automated tests** passed. Markers leave samples, motion phases, path geometry and duration unchanged in both backends. Coverage includes per-move arc distance, joined splines, direction changes, crossing paths, equal-position order, endpoint actions before subsequent commands, stable IDs, validation, persistence and calibration independence.
- Generated Java parity checks marker identity, value, order and scheduling against the real libraries. Deliberately altered callbacks or thresholds are rejected. Compiled runtime checks cover exact-once dispatch, progress jitter, segment jumps, Stop and command failures. Pedro also rejects nonfinite follower progress; a real Follower/Foresight regression confirms the final 100% action runs before the completed tracker clears.
- All **15 Chrome scenarios** passed. New coverage includes click placement, dragging between moves, one-step undo, keyboard positioning, coincident markers, endpoint editing, offline curve edits, cancellation, converting a standalone action, save/reopen and real Pedro playback. The command state changes while pose continues advancing within a single trajectory. New controls and stacked markers were checked at 320 and 768 pixels, with screenshots inspected.
- TypeScript and the production build passed. Marker-containing exports compiled in the actual FTC SDK 11.0.0 Android fixtures: **seven Pedro classes** against Pedro 3.0.2 and **six Road Runner classes** against Road Runner 1.0.1. Exported integration guides explain each backend's trigger semantics.
- The publishable source scan found no credentials or local personal/device identifiers. Generated exports and browser artifacts remain ignored.

Pedro triggers follow feedback progress, including native momentum-preserving segment skipping. Road Runner triggers follow commanded trajectory displacement. Preview and software verification do not establish exact physical trigger location, mechanism readiness or robot clearance; confirm those on the robot.

## GitHub Pages and portable project files

Verified November 16, 2026. The Pages edition needs only static assets; it runs
preview in a browser worker and bundles the same Java generators and templates
used by the local edition.

- All **89 automated tests** passed. New checks compare browser curve geometry
  to both pinned JVM libraries, preserve marker ordering and continuous motion,
  enforce browser processing limits, and exercise draft recovery/conflicts.
  Browser-generated Java bundles match the local bundles byte for byte for
  both backends and mixed mechanism configurations.
- All **15 local Chrome scenarios** and **four Pages Chrome scenarios** passed.
  Pages checks cover the repository subpath, preview and marker playback,
  editing, download/reopen, refresh recovery, both Java exports, blocked storage,
  damaged drafts, concurrent tabs, oversized files, no API requests and a
  320-pixel layout. Rebuilding a project now remounts the playback slider so
  native range clamping cannot leave React's displayed time stale.
- TypeScript and both local/static builds passed. The Pages artifact contains
  five files totaling about **570 KB**, including root `index.html`, with no
  symlinks, API endpoints, Node runtime dependencies, credentials or local
  personal/device identifiers detected in the artifact/publication scan.
- GitHub accepted public Pages hosting with HTTPS while the repository remained
  private. The workflow uploads only `dist/`, uses verified action pins, and
  limits deployment to `main` with deployment-only write/identity permissions.

Online timing is explicitly estimated. Pedro curve sampling matches the checked
library geometry; Road Runner quintic geometry is sampled with an approximate
arc-distance lookup. Use the local app for real-library preview and Road Runner
motion profiles. Project data remains in browser storage or downloaded files;
browser drafts are not cloud backups. See [hosting requirements](hosting.md).

## Portable Pedro exports on FTC SDK 12

The acceptance harness exports a synthetic project through the CLI and the
browser’s GitHub Pages build. It compares the complete ZIP contents and compiles
each export in a fresh FTC SDK 12.0.0 checkout with Pedro 3.0.2, Dashboard 0.6.0
and an empty TeamCode source directory. Run the same workflow locally using
the [SDK fixture instructions](../fixtures/pedro/README.md).

The Java regressions exercise saved calibration selection, heading noise,
mixed-wheel power caps, stationary starts, localizer snapshots and STOP during
path, turn, wait and mechanism operations. The Pages browser tests cover signed
calibration values through file import, editing, save, reopen and Java export.
Check physical startup, heading response and tracking on the configured robot.
[Runtime configuration and sensor checks](pedro.md#runtime-configuration)

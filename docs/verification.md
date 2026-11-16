# Initial implementation verification

Verified on November 16, 2026 with Node 26.11.1, npm 11.20.0, JDK 21.0.2 and Chrome 157 on macOS.

- `npm test` passed all 21 tests. Coverage includes units and frames, explicit turns and heading wrap, independent motor/encoder signs, deterministic serialization and exports, calibration invalidation, unsupported configurations, UTF-8 bridge requests, stale revisions, and real generated Java/worker parity.
- `npm run build` passed TypeScript validation and the Vite production build.
- `npm run test:browser` passed four Chromium scenarios. These exercised the robot inspector and sign controls, invalid IMU mounting, calibration staleness, field dragging and point placement at desktop and compact widths, route editing, undo/redo, playback/pause/scrubbing, project download/reload, and the eight-file export archive. A held older worker HTTP response was released after a newer result to verify stale-result rejection. Rendered screenshots were inspected.
- The desktop proof used actual Road Runner core/actions 1.0.1. Its line/spline/turn/wait sequence generated 470 samples across five action phases over 11.68415386181009 commanded seconds. Generated Java was compiled with Java 8 source compatibility and matched the worker's sampled positions, headings and timing.
- CLI export validation of the checked-in example returned the expected assumed-calibration warning and no errors. Preview and export both completed. The example route generated 288 samples over 7.164213562373094 seconds. Repeated exports were byte-identical, including after object-key reordering and signed-zero save/load.
- The pinned Android fixture compiled all four generated Java classes with `:TeamCode:compileDebugJavaWithJavac`. The final bundle also passed `:TeamCode:assembleDebug` in a temporary checkout of the same pinned quickstart. The fixture checked class outputs explicitly.

The machine's normal Android SDK lacked Build Tools 34.0.0. Verification used an isolated temporary SDK at `/tmp/ftc-planner-sdk.80gW36Ya` and a writable Gradle cache at `/private/tmp/ftc-autonomous-planner-gradle`. Reproduction on this machine can use those paths while present. A new machine should install the packages in the fixture guide and set `ANDROID_HOME` accordingly.

Chrome required an approved launch outside the shell sandbox after a sandboxed launch aborted. Java emitted Java 8 source deprecation warnings. Android emitted upstream SDK XML/metrics warnings. These checks completed successfully.

The software verification covers commanded trajectory consistency, generated compilation, and editor behavior. Motor wiring, encoder hardware polarity, calibration values, IMU mounting and physical tracking require robot testing. The example values are assumptions. The application remains limited to the documented mecanum/drive-encoder/IMU export profile. Interactive spline handles and executable tracking-pod localization remain follow-up work.

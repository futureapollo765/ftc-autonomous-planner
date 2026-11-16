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

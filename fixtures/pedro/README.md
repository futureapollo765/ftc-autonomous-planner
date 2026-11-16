# Pedro FTC compilation fixture

`pin.json` fixes Pedro core/revhub 3.0.2 and the FTC SDK 11.0.0 Android build environment. The SDK environment is the same immutable quickstart checkout used by the existing Road Runner fixture; the generated Pedro Java classes use only Pedro and FTC SDK APIs. The check adds the pinned Pedro dependencies from Maven Central to TeamCode, then compiles all six generated sources with the real Android Gradle build.

```sh
npm run planner -- export examples/biobuzz-pedro.ftcplan.json /tmp/pedro-export
ANDROID_HOME=/path/to/android-sdk node fixtures/pedro/check.mjs /tmp/pedro-export
```

Use a JDK supported by Gradle 8.9 (verification uses Java 21), Android platform 30, and Android build tools 34.0.0. The fixture checks these prerequisites, verifies the fetched commit and Gradle distribution checksum, and removes its temporary checkout afterward. A dependency cache can be supplied with `GRADLE_USER_HOME`. The temporary Android user directory avoids adding user-specific configuration to the repository.

The fixture proves source compatibility, not motor directions or physical tuning. Test both the drive-encoder and tracking-wheel configurations when changing the runtime. The automated `packages/export-pedro/localizer.test.ts` test separately uses hardware doubles with real Pedro core to verify arbitrary pod angles/offsets, shifted pose origin, mixed encoder and SDK motor directions, encoder and yaw wrap, body velocities and SE(2) pose integration. The full Android build ensures the doubles do not substitute for actual FTC API compatibility. `packages/planning/pedro.test.ts` compiles and samples the generated route against the actual pinned Pedro core and compares it with the worker, including connected curves, headings, waits and full turns.

When custom devices are enabled, the fixture also compiles `PlannedDevices.java`, bringing the total to seven generated sources. Mechanism lifecycle, units, limits and alias checks are covered by `packages/export-devices/devices.test.ts`; both backend schedulers are checked in `packages/planning/devices.test.ts`.

The export's `INTEGRATION.md` describes hardware mapping, localization equations, calibration units and runtime limitations. Configured Pedro calibration remains separate from Road Runner tuning. Consecutive moving segments form a `CompoundPath`; waits and relative turns split it. Smooth motion requires aligned curve tangents, measured tuning, and on-robot validation. Pedro runtime duration is feedback-driven; desktop timing and angular limits are estimates.

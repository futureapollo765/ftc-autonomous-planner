# Clean FTC SDK 12 export check

Run the synthetic export acceptance from the planner directory with JDK 21, Android platform 30 and Android Build Tools 35.0.0 installed.

```sh
npm ci
npx playwright install chromium
node fixtures/pedro/accept.mjs
```

The check constructs a synthetic project from the standard editor defaults, builds the Pages site, then imports, edits, saves and reopens the project in Chromium. It downloads the full setup ZIP and two individual route programs and compares their contents with the generator. The named OpModes are compiled alongside the shared setup and tested for menu registration and selection of their own routes. The Java route tests check four connected segments, cubic control points, constant, linear and tangent headings, per-move velocity and nominal-duration constraints, and marker dispatch.

Each export is compiled separately in an empty TeamCode module from FIRST's official FTC SDK v12.0 commit recorded in `pin.json`. Only generated Java enters the production source set. The fixture adds Pedro core and revhub 3.0.2 from Maven Central and FTC Dashboard 0.6.0 from its Maven repository. Tests run on the JVM with JUnit and Mockito. They cover the real Foresight follower and Mecanum wheel mixing under noisy heading and 100 stationary frames at 20 ms at power caps 0.20 and 1.0. Further checks exercise the guarded heading response, acceleration from the previous coast target, optional bench startup ramp, transitions between per-move limits, exact 2.5-inch gain switch, saved profile selection, odometry, device actions, and START/STOP/cleanup behavior. Field startup, braking, pod calibration and physical mechanism behavior still require robot testing.

To compile a different Pedro export, pass its directory to the checker. The optional `--synthetic` flag runs the JVM assertions for the generated test project.

```sh
npm run planner -- export-setup path/to/project.ftcplan.json /tmp/pedro-export
node fixtures/pedro/check.mjs /tmp/pedro-export
```

`ANDROID_HOME` selects the Android SDK. `FTC_PLAN_CHROME` selects an installed Chromium executable. `FTC_SDK_GIT_SOURCE` can point to a local Git mirror containing the pinned commit. The checker fetches that git object into a new checkout and verifies its SHA. `GRADLE_USER_HOME` selects the dependency cache. With dependencies already cached, set `FTC_GRADLE_OFFLINE=1` for offline Gradle resolution. All temporary project directories are removed on completion. The independent Road Runner build fixture lives in `fixtures/ftc`.

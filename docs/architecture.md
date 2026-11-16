# Architecture decision 001 — Road Runner 1.0.1 and FTC quickstart

This records the original Road Runner backend, which remains available for saved projects. New projects default to Pedro 3.0.2; see [the Pedro architecture and compatibility guide](pedro.md) for that backend's curve pipeline, runtime, calibration and timing differences.

## Dependency pins

| Component | Version or revision |
| --- | --- |
| Road Runner `com.acmerobotics.roadrunner:core` | 1.0.1 |
| Road Runner `com.acmerobotics.roadrunner:actions` | 1.0.1 |
| Road Runner Android adapter `com.acmerobotics.roadrunner:ftc` | 0.1.25 |
| FTC Dashboard Android `com.acmerobotics.dashboard:dashboard` and desktop `com.acmerobotics.dashboard:core` | 0.5.1 |
| FTC SDK | 11.0.0 |
| Road Runner quickstart | `6e63a7792e9bb6958798bf46fc03d84765b50c51` |
| Gradle wrapper and Android Gradle Plugin | Gradle 8.9 and AGP 8.7.0 |
| Android target | Compile SDK 30, min SDK 24, target SDK 28, Build Tools 34.0.0 |
| Java | JDK 17 or newer for the desktop worker, Java 8 source and target for generated TeamCode, JDK 21.0.2 for verification |

[Road Runner installation and artifact versions](https://rr.brott.dev/docs/v1-0/installation/) · [Pinned quickstart dependencies](https://github.com/acmerobotics/road-runner-quickstart/blob/6e63a7792e9bb6958798bf46fc03d84765b50c51/TeamCode/build.gradle) · [FTC SDK dependencies](https://github.com/acmerobotics/road-runner-quickstart/blob/6e63a7792e9bb6958798bf46fc03d84765b50c51/build.dependencies.gradle) · [Gradle wrapper pin](https://github.com/acmerobotics/road-runner-quickstart/blob/6e63a7792e9bb6958798bf46fc03d84765b50c51/gradle/wrapper/gradle-wrapper.properties)

The [FTC fixture pin](../fixtures/ftc/pin.json) records the compile target included in each export manifest. The [worker dependency lock](../jvm/roadrunner-worker/dependencies.lock.json) pins desktop JARs by version and SHA-256. The launcher downloads them from Maven Brott and Maven Central, then caches them with the compiled worker. The Android fixture uses the quickstart Gradle wrapper and checks the generated sources through TeamCode's Android Gradle Java compilation task.

## Project and command pipeline

A schema-version-1 project owns chassis dimensions, motor and sensor bindings, calibration, field, route, export target and display settings. Both editor and CLI share the project parser, validation, serialization, motion resolver and exporter. A stable project hash and a separate configuration hash accompany each preview request. The editor displays a compiled result only when both still match the current edit.

The motion resolver emits the start pose, units, resolved line and spline tangents, signed turn deltas, wait durations, and numeric constraints. The desktop JVM compiles these operations into a Road Runner `TrajectoryActionBuilder` action tree. The Java exporter emits calls to the same builder methods in the same order. Both configure zero start/end velocity, arc length tolerance `1e-6` and `ProfileParams(0.25, 0.1, 1e-2)`, following the pinned quickstart. Mecanum wheel and angular velocity constraints apply to path profiles. In-place turns use their angular velocity and acceleration constraints. [Road Runner builder reference](https://rr.brott.dev/docs/v1-0/builder-ref/) · [Road Runner Actions](https://rr.brott.dev/docs/v1-0/actions/) · [Pinned quickstart builder](https://github.com/acmerobotics/road-runner-quickstart/blob/6e63a7792e9bb6958798bf46fc03d84765b50c51/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/MecanumDrive.java)

The desktop action factories retain the actual `TimeTrajectory` and `TimeTurn` profiles. The sampler follows the resulting sequential actions and wait durations, typically sampling every 25 ms and including phase boundaries. The desktop classpath uses only JVM artifacts. The generated FTC package supplies hardware bindings, drive-encoder or tracking-wheel localization with IMU heading, trajectory following, and an interruptible LinearOpMode. The preview reports commanded motion and timing. On-robot tracking depends on measured calibration and drive tuning. [Road Runner tuning](https://rr.brott.dev/docs/v1-0/tuning/)

Path-action markers attach to each move by arc-length fraction. Both worker and
generated route schedule Road Runner's native `afterDisp` callbacks, which run
alongside the existing trajectory without changing its profile. A per-run
dispatcher preserves saved order when parallel callbacks share a boundary,
including a move's endpoint marker before a following Stop. The desktop sampler
walks those parallel branches and validates command identity, values, order and
timing in addition to motion. Triggers follow commanded trajectory progress;
they do not establish measured arrival or mechanism readiness. See
[device-action behavior](devices.md).

## Coordinates and calibration

- Store inches, radians and seconds. Convert to display millimeters or degrees at the editor boundary.
- The field frame begins at field center with +X right and +Y up. Screen rendering inverts Y. The robot body uses +x forward, +y left and +z up. Field heading starts on +X and grows counterclockwise. The supported Road Runner adapter uses the same planar pose convention.
- Chassis coordinates measure wheel locations and the configured pose origin from the chassis rectangle center. The mecanum adapter requires the pose origin at the center of the wheel rectangle. The footprint rotates around this origin.
- The FTC universal IMU maps its mounting orientation into SDK robot axes of +X right, +Y forward and +Z up. Convert SDK vectors to planner axes with `(sdkY, -sdkX, sdkZ)`. SDK and planner yaw share the same counterclockwise sign. The localizer applies wrapped consecutive yaw differences to the starting field heading. The route stores signed relative turns and the preview retains their unwrapped accumulated headings. [FIRST universal IMU axes and mounting](https://ftc-docs.firstinspires.org/en/latest/programming_resources/imu/imu.html)
- Calibrated inches per tick, lateral inches per tick and effective track width are separate from the physical wheel dimensions. Feedforward coefficients use volts, volts-seconds per inch and volts-seconds squared per inch. Encoder scale describes decoded counts per motor revolution times motor revolutions per wheel revolution. Each independent encoder sign is relative to SDK counts with the motor direction set to `FORWARD`. Road Runner's `RawEncoder` removes the motor-direction sign before applying the encoder sign. Calibration status follows a fingerprint of its geometry and hardware inputs.
- The schema stores each tracking pod's rolling direction and signed lever arm. For body position `(x, y)` relative to the pose origin and rolling angle `a`, the offset is `x*sin(a) - y*cos(a)`. The loader supports legacy two-pod configurations and a general tracking-wheels mode with at least two independent rolling directions. The generated localizer subtracts each wheel’s rotational contribution before solving for body translation and velocity, using IMU heading. Additional wheels contribute to the least-squares fit. Cached signed offsets are normalized from geometry.

## Proof and parity checks

From the repository root with Node and a JDK on the path, run:

```sh
node jvm/roadrunner-worker/worker.mjs < jvm/roadrunner-worker/proof-request.json
node --import tsx --test tests/planning.test.ts
```

The proof compiles a line, spline, positive and negative full turns, and waits using Road Runner 1.0.1. The parity test invokes the production Java generator, compiles the emitted route class for Java 8, runs its builder on the JVM, and compares phase boundaries plus every sampled position and heading under identical constraints. The [FTC fixture](../fixtures/ftc/README.md) separately checks the generated OpMode, route, configuration and drive against the Android project.

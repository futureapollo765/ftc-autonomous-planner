import { PEDRO_CALIBRATION_KEYS, WHEEL_ROLES, canonicalJson, configurationHash, pedroRuntimeSettings, projectHash, serializeProject, validateProject, type Project } from '../project/index.ts';
import { trackingWheelModel } from '../geometry/index.ts';
import { resolvedGeometryWarnings, resolvePedroProject, type ResolvedPedroMotion, type PedroMove } from '../planning/pedro.ts';
import { deviceIntegrationGuide, deviceJavaFiles, hasEnabledDevices } from '../export-devices/index.ts';
import { markerRuntime } from './marker-runtime.ts';

const javaDirectory = 'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/ftcplan/';
const packageLine = 'package org.firstinspires.ftc.teamcode.ftcplan;\n';
function number(value: number): string {
  if (!Number.isFinite(value)) throw new Error('Cannot export a non-finite Java number');
  const literal = String(value);
  return /[.e]/u.test(literal) ? literal : `${literal}.0`;
}
function constantName(key: string): string { return key.replace(/[A-Z]/g, character => `_${character}`).toUpperCase(); }
function point(value: { x: number; y: number }): string { return `Vector2D.cartesian(${number(value.x)}, ${number(value.y)})`; }
function path(move: PedroMove): string {
  const geometry = move.type === 'line'
    ? `new Line(${point(move.start)}, ${point(move.end)})`
    : `new BezierCurve(${[move.start, ...move.controls, move.end].map(point).join(', ')})`;
  const heading = move.headingMode === 'constant' ? `.constant(${number(move.start.heading)})`
    : move.headingMode === 'linear' ? `.linear(${number(move.start.heading)}, ${number(move.end.heading)})` : '.tangent()';
  const segment = `new AtomicPath(${geometry})${heading}`;
  return move.speedLimit === undefined ? segment
    : `withSpeed(${segment}, velocityLimit, ${number(move.speedLimit)})`;
}

function hasMoveTiming(motion: ResolvedPedroMotion): boolean {
  return motion.operations.some(operation => 'speedLimit' in operation);
}

/** This class is also compiled and sampled by the desktop worker's geometry parity check. */
export function generatePedroRoute(motion: ResolvedPedroMotion): string {
  const speedArgument = hasMoveTiming(motion) ? 'com.pedropathing.config.ConfigVar<Double> velocityLimit' : '';
  const timingMethods = speedArgument ? `
    /** Geometry-only view for diagnostics. Pass the follower's own constraint for timed driving. */
    public static Path[] paths() { return paths(null); }
    private static Path withSpeed(Path path, ${speedArgument}, double speed) {
        return velocityLimit == null ? path : path.with(velocityLimit.at(Math.min(velocityLimit.get(), speed)));
    }
` : '';
  const paths: string[] = [];
  const kinds: number[] = [];
  const values: number[] = [];
  const deviceIds: string[] = [];
  const commands: string[] = [];
  const reversalStops: boolean[] = [];
  const markerGroups: string[] = [];
  const stepGroups: string[] = [];
  const addOperation = (kind: number, value: number, deviceId = '', command = '') => {
    kinds.push(kind); values.push(value); deviceIds.push(deviceId); commands.push(command);
  };
  let connected: string[] = [];
  let connectedSteps: number[] = [];
  let connectedMarkers: string[] = [];
  const flush = (reversal = false) => {
    if (!connected.length) return;
    paths.push(`new CompoundPath(\n            ${connected.join(',\n            ')}\n        )`);
    reversalStops.push(reversal);
    markerGroups.push(`new Marker[]{${connectedMarkers.join(', ')}}`);
    stepGroups.push(`new int[]{${connectedSteps.join(', ')}}`);
    connected = [];
    connectedSteps = []; connectedMarkers = [];
    addOperation(0, 0);
  };
  for (const [operationIndex, operation] of motion.operations.entries()) {
    if (operation.type === 'line' || operation.type === 'bezier') {
      const segmentIndex = connected.length;
      const stepIndex = operation.stepIndex ?? operationIndex;
      connected.push(path(operation)); connectedSteps.push(stepIndex);
      for (const marker of [...(operation.markers ?? [])].sort((a, b) => a.progress - b.progress)) {
        connectedMarkers.push(`new Marker(${JSON.stringify(marker.id)}, ${stepIndex}, ${segmentIndex}, ${number(marker.progress)}, ${JSON.stringify(marker.deviceId)}, ${JSON.stringify(marker.command)}, ${number(marker.value ?? 0)})`);
      }
      if (operation.stopAtEnd === 'reversal') flush(true);
    }
    else if (operation.type === 'turn' || operation.type === 'wait') {
      flush();
      addOperation(operation.type === 'turn' ? 1 : 2, operation.type === 'turn' ? operation.angle : operation.seconds);
    } else if (operation.type === 'device') {
      flush();
      addOperation(3, operation.value ?? 0, operation.deviceId, operation.command);
    }
  }
  flush();
  return `${packageLine}
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.curves.Line;
import com.pedropathing.paths.curves.bezier.BezierCurve;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.AtomicPath;
import com.pedropathing.paths.CompoundPath;

// Centered planner coordinates, inches and radians. Each CompoundPath ends before an intentional reversal.
public final class PlannedPedroRoute {
    private PlannedPedroRoute() {}
    public static Pose startPose() { return new Pose(${number(motion.start.x)}, ${number(motion.start.y)}, ${number(motion.start.heading)}); }
${timingMethods}    public static Path[] paths(${speedArgument}) { return new Path[]{
        ${paths.join(',\n        ')}
    }; }
    // 0 = compound path, 1 = relative turn, 2 = wait, 3 = device command. Paths are consumed in order.
    public static int[] kinds() { return new int[]{${kinds.join(', ')}}; }
    public static double[] values() { return new double[]{${values.map(number).join(', ')}}; }
    public static String[] deviceIds() { return new String[]{${deviceIds.map(value => JSON.stringify(value)).join(', ')}}; }
    public static String[] commands() { return new String[]{${commands.map(value => JSON.stringify(value)).join(', ')}}; }
    public static int[][] stepIndices() { return new int[][]{${stepGroups.join(', ')}}; }
    public static boolean[] reversalStops() { return new boolean[]{${reversalStops.join(', ')}}; }
    public static Marker[][] markers() { return new Marker[][]{${markerGroups.join(', ')}}; }
${markerRuntime}
}
`;
}

function generateConfiguration(project: Project, template: string): string {
  const settings: string[] = [];
  const add = (type: string, key: string, literal: string) =>
    settings.push(`    public static volatile ${type} ${key} = ${literal};`);
  const runtime = pedroRuntimeSettings(project);
  const motors = WHEEL_ROLES.map(role => project.robot.drive.motors[role]);
  add('String[]', 'MOTOR_NAMES', `new String[]{${motors.map(motor => JSON.stringify(motor.name)).join(', ')}}`);
  add('int[]', 'MOTOR_DIRECTIONS', `new int[]{${motors.map(motor => motor.direction).join(', ')}}`);
  add('int[]', 'ENCODER_DIRECTIONS', `new int[]{${motors.map(motor => motor.encoder.direction).join(', ')}}`);
  const imu = project.robot.imu;
  add('String', 'IMU_NAME', JSON.stringify(imu.name));
  add('String', 'LOGO_FACING', JSON.stringify(imu.logoFacing));
  add('String', 'USB_FACING', JSON.stringify(imu.usbFacing));
  add('boolean', 'IMU_USE_ARBITRARY_ORIENTATION', String(imu.mountingMode === 'arbitrary'));
  add('boolean', 'IMU_ORIENTATION_CONFIRMED', String(imu.orientationConfirmed ?? false));
  for (const axis of ['z', 'y', 'x'] as const) {
    add('double', `IMU_ROTATION_${axis.toUpperCase()}_DEGREES`, number(imu.rotationDegrees?.[axis] ?? 0));
  }
  const tracking = project.robot.localization.type !== 'drive-encoders';
  const pods = tracking ? trackingWheelModel(project.robot.localization.pods, project.robot.geometry.poseOrigin) : [];
  add('boolean', 'USE_TRACKING_WHEELS', String(tracking));
  add('String[]', 'POD_NAMES', `new String[]{${pods.map(pod => JSON.stringify(pod.name)).join(', ')}}`);
  add('int[]', 'POD_DIRECTIONS', `new int[]{${pods.map(pod => pod.direction).join(', ')}}`);
  for (const [key, values] of Object.entries({
    POD_IN_PER_TICK: pods.map(pod => pod.inPerTick), POD_COS: pods.map(pod => pod.cos),
    POD_SIN: pods.map(pod => pod.sin), POD_OFFSETS: pods.map(pod => pod.signedOffset),
  })) add('double[]', key, `new double[]{${values.map(number).join(', ')}}`);

  // Retain configured fallback scales with tracking selected. Missing scales leave
  // drive-encoder mode unarmed until the operator supplies its calibration.
  const scale = project.calibration.inPerTick;
  const lateral = project.calibration.lateralInPerTick;
  add('double', 'IN_PER_TICK', number(scale ?? 0));
  add('double', 'LATERAL_MULTIPLIER', number(scale && lateral && Number.isFinite(scale / lateral) ? scale / lateral : 0));
  for (const key of PEDRO_CALIBRATION_KEYS) {
    const value = project.pedroCalibration?.[key];
    if (value == null) throw new Error(`Missing Pedro tuning: ${key}`);
    add('double', constantName(key), number(value));
  }
  for (const key of ['maxWheelVel', 'minProfileAccel', 'maxProfileAccel'] as const) {
    add('double', constantName(key), number(project.limits[key]));
  }
  for (const [key, value] of Object.entries({
    MAX_DRIVE_POWER: runtime.maxDrivePower, MAX_PATH_SPEED: runtime.maxPathSpeed, HEADING_KP_LIMIT: runtime.headingKpLimit,
    HEADING_DEADBAND_DEGREES: runtime.headingDeadbandDegrees, MAX_HEADING_FEEDBACK: runtime.maxHeadingFeedback,
    DRIVE_STARTUP_POWER_PER_SECOND: runtime.driveStartupPowerPerSecond,
  })) add('double', key, number(value));
  add('boolean', 'USE_STARTUP_POWER_RAMP', String(runtime.useStartupPowerRamp));
  add('boolean', 'USE_SAVED_CALIBRATION', String(runtime.useSavedCalibration));
  add('boolean', 'REQUIRE_SAVED_CALIBRATION', String(runtime.requireSavedCalibration));
  settings.push(`    public static final String SAVED_PROFILE_ID = ${JSON.stringify(runtime.savedProfileId)};`);
  settings.push(`    public static final String SOURCE_PROVENANCE = ${JSON.stringify(project.pedroCalibration!.provenance)};`);
  return template.replace('    // GENERATED PROJECT SETTINGS', () => settings.join('\n'));
}

export const pedroTemplateNames = [
  'PlannedPedroAuto', 'PlannedPedroConfig', 'PlannerPedroRobot', 'PlannerPedroLocalizer',
  'PlannerForesight', 'PlannerDriveRamp', 'PlannerHeadingControl', 'PlannerHeadingSettling', 'PlannerHardwareLookup', 'PlannerControlTrace',
  'ForesightHardwareFingerprint', 'ForesightCalibration', 'PlannerSensorCheck',
] as const;
export type PedroTemplateName = typeof pedroTemplateNames[number];
export type PedroExportAssets = {
  pins: typeof import('../../fixtures/pedro/pin.json');
  templates: Record<PedroTemplateName, string>;
  trackingMath: string;
};

/** Shared browser/CLI generator; templates are supplied by the host at build/load time. */
export function exportPedroBundleWithAssets(project: Project, assets: PedroExportAssets): Record<string, string> {
  if (project.exportTarget !== 'pedro-3.0') throw new Error('Select the Pedro 3.0 export target');
  const issues = validateProject(project, 'export');
  const errors = issues.filter(issue => issue.severity === 'error');
  if (errors.length) throw new Error(errors.map(issue => `${issue.path} — ${issue.message}`).join('\n'));
  const resolved = resolvePedroProject(project);
  const warnings = [...issues.filter(issue => issue.severity === 'warning'), ...resolvedGeometryWarnings(resolved.motion).map(message => ({path: 'routine', severity: 'warning' as const, message}))];
  if (project.routine.steps.some(step => step.type === 'spline')) warnings.push({path:'routine', severity:'warning', message:'Legacy spline endpoint tangents were converted to cubic Bezier controls with chord/3 handle lengths; review the converted curve geometry.'});
  const { pins, trackingMath } = assets;
  const hasDevices = hasEnabledDevices(project);
  const sources = pedroTemplateNames.map(name => {
    const template = assets.templates[name];
    const source = name === 'PlannedPedroConfig' ? generateConfiguration(project, template)
      : name === 'PlannedPedroAuto' ? template.replace('/* route speed constraint */',
        hasMoveTiming(resolved.motion) ? 'robot.routeSpeedConstraint()' : '') : template;
    return [`${javaDirectory}${name}.java`, source];
  });
  return {
    ...deviceJavaFiles(project, true),
    ...Object.fromEntries(sources),
    [`${javaDirectory}TrackingWheelMath.java`]: trackingMath,
    [`${javaDirectory}PlannedPedroRoute.java`]: generatePedroRoute(resolved.motion),
    'project.ftcplan.json': serializeProject(project),
    'resolved-motion.json': canonicalJson(resolved, 2) + '\n',
    'manifest.json': JSON.stringify({ formatVersion: 1, backend: 'pedro-3.0', projectHash: projectHash(project), configurationHash: configurationHash(project), calibration: project.pedroCalibration?.provenance, dependencies: pins, warnings }, null, 2) + '\n',
    'INTEGRATION.md': integrationGuide(project, pins, warnings.map(warning => warning.message), hasDevices),
  };
}


function integrationGuide(project: Project, pins: PedroExportAssets['pins'], warnings: string[], hasDevices: boolean): string {
  const { start } = project.routine;
  const runtime = pedroRuntimeSettings(project);
  const tracking = project.robot.localization.type !== 'drive-encoders';
  const podWiring = tracking ? project.robot.localization.pods.map(pod => {
    const wiring = pod.encoderSource ? ` on ${pod.encoderSource.hub} encoder channel ${pod.encoderSource.channel}` : '';
    return `- ${pod.name}${wiring}, ${pod.countsPerRevolution} decoded counts per ${pod.diameter}-inch wheel revolution.`;
  }).join('\n') : '';
  return `# Pedro ${pins.pedroCore} autonomous

${warnings.length ? '## Export notes\n\n' + warnings.map(warning => '- ' + warning).join('\n') + '\n\n' : ''}## Install

Use FTC SDK ${pins.ftcSdk}. Copy the exported ftcplan Java package into TeamCode. Keep your other OpModes. If updating an earlier export, merge any local changes to the same generated classes. Route, configuration and mechanism bindings are project-specific.

Add Maven Central and https://maven.brott.dev/ to Gradle repositories. Add these dependencies in TeamCode:

\`\`\`gradle
implementation 'com.pedropathing:core:${pins.pedroCore}'
implementation 'com.pedropathing:revhub:${pins.pedroRevhub}'
implementation 'com.acmerobotics.dashboard:dashboard:${pins.ftcDashboard}'
\`\`\`

## Hardware and first run

Use the exact hardware-map names in PlannedPedroConfig and PlannedDevices. Map each direct REV pod by its encoder socket's motor-channel name as an Unspecified Motor in the Robot Controller configuration. A dedicated pod's motor power socket stays empty. The localizer reads the explicit pod scale. Hub and port fields are wiring notes.

${tracking ? 'Active tracking encoders, in configuration order:\n\n' + podWiring : 'Active localization uses the four drive motor encoders and IMU.'}

1. Select **FTC Planner Sensor Check**. With the chassis level, verify pitch/roll near zero and increasing yaw on a hand turn counterclockwise. Hand-move along each configured pod direction and verify its signed displacement. Confirm the mounting in the project or Dashboard after checking the physical robot.
2. Place the configured chassis origin at (${start.x}, ${start.y}) inches and heading ${start.heading} radians. Select **FTC Planner Pedro Autonomous** and INIT. Check the profile source, selected/effective heading gain, sensor configuration and power cap before START. Initialization faults remain visible on the Driver Station. Correct the fault, then STOP and INIT again.
3. Test at the exported wheel power cap (${runtime.maxDrivePower}). STOP if heading oscillates. During motion, Driver Station and Dashboard report target/measured speed, heading/error, path progress, path speed fraction and acceleration, commanded components and actual SDK wheel commands at about 10 Hz. If substantial commanded power produces no motion, stop and check voltage, wiring and mechanics.

## Control trace

Every active follower update records a sample in memory. After motor and mechanism cleanup, the latest 4,096 samples are written to **FIRST/data/planner-pedro-last.csv** on the controller. Copy the CSV before the next run. Compare the signed target and measured velocities on the same field X or Y axis through a turnaround. Target velocity is projected onto the current path tangent. The CSV includes loop start and interval, sensor-read duration, fused observation sequence, SDK IMU acquisition time and age, path and segment, signed cross-track error, translation and heading corrections, braking and four commanded wheel powers. Times ending in _ns are monotonic nanoseconds. An unavailable IMU timestamp is 0, an unknown age is −1, and NaN marks an inapplicable control value. Dashboard updates every 100 ms. The 10 ms control-loop sleep follows sensor reads and processing.

Timestamped IMU samples that repeat retain the last coherent motion estimate. Encoders accumulate until a new observation. A sustained stale timestamp faults after 250 ms. Drivers that never supply timestamps integrate using the host clock. The acquisition timestamp describes the SDK observation and does not establish the sensor chip’s internal refresh rate.

## Motion and mechanisms

Field coordinates are centered, in inches. Heading is counterclockwise from field +X. The robot body axes are +X forward and +Y left. The IMU mount uses the configured cardinal axes or SDK intrinsic ZYX angles in degrees.

Adjacent moves share a Pedro CompoundPath until a travel reversal of 179° or greater. At a reversal Pedro ends the incoming path, brakes, and checks measured speed and endpoint tolerances before starting the next path. For a rolling turn, reshape the Bézier handles into a finite-radius curve with matching join tangents. A move's speed or nominal travel time, when set, supplies a native Foresight velocity constraint for that segment. Duration uses sampled arc length divided by requested seconds and the global speed ceiling. Heading changes, braking, startup ramp and available drive power can extend actual travel time. A Wait step holds at a stop for its entered duration. Align join tangents for smooth motion. An explicit turn, wait or standalone device command ends a block. A path marker latches a mechanism command during motion. Marker distance is measured on its own segment using 256 sampled intervals; the runtime dispatches against actual follower progress. A zero-distance marker runs before the first drive update. Path skipping flushes any remaining markers on the previous segment; equal-progress markers retain their saved order. Place precision-sensitive actions ahead of the native segment transition. STOP, timeout and command failures abort further dispatch. The movement timeout (${project.pedroCalibration!.pathTimeoutSeconds} s) covers each entire compound path. Turns track unwrapped IMU yaw. ${hasDevices ? 'Only explicitly scheduled mechanism commands actuate devices after START.' : 'This project has no enabled mechanism devices.'}

Tracking wheels use their configured rolling direction, scale and position relative to the pose origin. The localizer subtracts (-y*cos(a)+x*sin(a))*dHeading from each wheel's travel before solving translation by least squares. It uses the same observation for velocity. Reading raw counts reverses the SDK motor direction exactly once before applying pod polarity. Every active pod must refer to a distinct encoder. A drive motor can supply its own encoder connector by sharing the same hardware-map name. The START baseline leaves hardware encoder counts intact. Drive-encoder fallback uses its own configured forward and lateral scales.

## Tuning and saved profiles

The exported source tuning is **${project.pedroCalibration!.provenance}**. In the piecewise translation controllers, absolute position error below 2.5 inches uses the secondary gain. At or above 2.5 inches, the primary gain applies. Foresight consumes the signed brake fits and separate coast/brake feedforward terms. Its deceleration constraint uses the smaller of the route limit and both selected natural decelerations. Endpoint settling also checks angular speed and a conservative braking bound.

Dashboard **PlannedPedroConfig** applies mounting, calibration and policy edits at the next INIT. MAX_DRIVE_POWER applies live to the allocator and every mixed wheel output. With USE_SAVED_CALIBRATION enabled, a complete matching 17-value profile in the Robot Controller private file **files/${runtime.savedProfileId}-tuning/foresight-v1.properties** overrides the source tuning. Use the same saved profile ID in the tuner and autonomous exports. Profile identity covers active encoder hardware, geometry and IMU mounting. Corrupt, incomplete or mismatched profiles block INIT. A missing file uses the source when the profile is optional. REQUIRE_SAVED_CALIBRATION blocks a missing profile and requires loading to be enabled.

After selecting the profile, autonomous caps effective heading gain at ${runtime.headingKpLimit}, subtracts a continuous ${runtime.headingDeadbandDegrees}° deadband and bounds heading feedback at ${runtime.maxHeadingFeedback} power. The raw heading gain remains available for inspection. Autonomous uses the project's speed and acceleration settings to advance Pedro's coasting target across successive active updates, even from stationary encoders. Each update counts at most 0.05 s. The path speed fraction is ${runtime.maxPathSpeed}, with a live wheel-power ceiling of ${runtime.maxDrivePower}. The optional translation-only bench ramp is ${runtime.useStartupPowerRamp ? 'enabled at '+runtime.driveStartupPowerPerSecond+' power/s' : 'disabled'}. STOP, braking, heading and cap reductions remain immediate. The separate identification drivetrain factory provides full power without the startup ramp for a tuner's explicitly confirmed run.

The exported PlannerForesight converts remaining distance to braking speed using the active profile’s signed directional coefficients. Positive quadratic fits use Pedro 3.0.2’s native calculation. For a concave fit, the controller takes the lower root and caps speed at the earlier of the fit’s vertex and the calibrated speed in that direction. This behavior is active at INIT with either project or robot-loaded tuning.

The preview verifies curve geometry and estimates time using project limits. Physical mounting, traction, braking, mechanism operation and startup require robot checks.

${hasDevices ? deviceIntegrationGuide : ''}`.trimEnd() + '\n';
}

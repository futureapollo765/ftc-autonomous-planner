import { readFile } from 'node:fs/promises';
import { PEDRO_CALIBRATION_KEYS, WHEEL_ROLES, canonicalJson, configurationHash, projectHash, serializeProject, validateProject, type Project } from '../project/index.ts';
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
  return `new AtomicPath(${geometry})${heading}`;
}

/** This class is also compiled and sampled by the desktop worker's geometry parity check. */
export function generatePedroRoute(motion: ResolvedPedroMotion): string {
  const paths: string[] = [];
  const kinds: number[] = [];
  const values: number[] = [];
  const deviceIds: string[] = [];
  const commands: string[] = [];
  const markerGroups: string[] = [];
  const stepGroups: string[] = [];
  const addOperation = (kind: number, value: number, deviceId = '', command = '') => {
    kinds.push(kind); values.push(value); deviceIds.push(deviceId); commands.push(command);
  };
  let connected: string[] = [];
  let connectedSteps: number[] = [];
  let connectedMarkers: string[] = [];
  const flush = () => {
    if (!connected.length) return;
    paths.push(`new CompoundPath(\n            ${connected.join(',\n            ')}\n        )`);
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

// Centered planner coordinates, inches and radians. Adjacent moves share a CompoundPath.
public final class PlannedPedroRoute {
    private PlannedPedroRoute() {}
    public static Pose startPose() { return new Pose(${number(motion.start.x)}, ${number(motion.start.y)}, ${number(motion.start.heading)}); }
    public static Path[] paths() { return new Path[]{
        ${paths.join(',\n        ')}
    }; }
    // 0 = compound path, 1 = relative turn, 2 = wait, 3 = device command. Paths are consumed in order.
    public static int[] kinds() { return new int[]{${kinds.join(', ')}}; }
    public static double[] values() { return new double[]{${values.map(number).join(', ')}}; }
    public static String[] deviceIds() { return new String[]{${deviceIds.map(value => JSON.stringify(value)).join(', ')}}; }
    public static String[] commands() { return new String[]{${commands.map(value => JSON.stringify(value)).join(', ')}}; }
    public static int[][] stepIndices() { return new int[][]{${stepGroups.join(', ')}}; }
    public static Marker[][] markers() { return new Marker[][]{${markerGroups.join(', ')}}; }
${markerRuntime}
}
`;
}

function generateConfiguration(project: Project): string {
  const constants: string[] = [];
  const add = (type: string, key: string, value: string) => constants.push(`    public static final ${type} ${key} = ${value};`);
  const motors = WHEEL_ROLES.map(role => project.robot.drive.motors[role]);
  add('String[]', 'MOTOR_NAMES', `new String[]{${motors.map(motor => JSON.stringify(motor.name)).join(', ')}}`);
  add('int[]', 'MOTOR_DIRECTIONS', `new int[]{${motors.map(motor => motor.direction).join(', ')}}`);
  add('int[]', 'ENCODER_DIRECTIONS', `new int[]{${motors.map(motor => motor.encoder.direction).join(', ')}}`);
  for (const [key, value] of Object.entries({ IMU_NAME: project.robot.imu.name, LOGO_FACING: project.robot.imu.logoFacing, USB_FACING: project.robot.imu.usbFacing })) add('String', key, JSON.stringify(value));
  const tracking = project.robot.localization.type !== 'drive-encoders';
  const pods = tracking ? trackingWheelModel(project.robot.localization.pods, project.robot.geometry.poseOrigin) : [];
  add('boolean', 'USE_TRACKING_WHEELS', String(tracking));
  add('String[]', 'POD_NAMES', `new String[]{${pods.map(pod => JSON.stringify(pod.name)).join(', ')}}`);
  add('int[]', 'POD_DIRECTIONS', `new int[]{${pods.map(pod => pod.direction).join(', ')}}`);
  for (const [key, values] of Object.entries({
    POD_IN_PER_TICK: pods.map(pod => pod.inPerTick), POD_COS: pods.map(pod => pod.cos),
    POD_SIN: pods.map(pod => pod.sin), POD_OFFSETS: pods.map(pod => pod.signedOffset),
  })) add('double[]', key, `new double[]{${values.map(number).join(', ')}}`);
  // These constants are unused in tracking-wheel mode; no drive scale assumptions are made there.
  const scale = tracking ? 0 : project.calibration.inPerTick;
  const lateral = tracking ? 0 : project.calibration.lateralInPerTick;
  if (scale === null || lateral === null) throw new Error('Missing drive encoder scales');
  add('double', 'IN_PER_TICK', number(scale));
  add('double', 'LATERAL_MULTIPLIER', number(tracking ? 1 : scale / lateral));
  for (const key of PEDRO_CALIBRATION_KEYS) {
    const value = project.pedroCalibration?.[key];
    if (value == null) throw new Error(`Missing Pedro tuning: ${key}`);
    add('double', constantName(key), number(value));
  }
  for (const key of ['maxWheelVel', 'minProfileAccel', 'maxProfileAccel'] as const) add('double', constantName(key), number(project.limits[key]));
  return `${packageLine}
// Pedro tuning provenance: ${project.pedroCalibration?.provenance}. Inches, radians, seconds.
public final class PlannedPedroConfig {
    private PlannedPedroConfig() {}
${constants.join('\n')}
}
`;
}

export async function exportPedroBundle(project: Project): Promise<Record<string, string>> {
  if (project.exportTarget !== 'pedro-3.0') throw new Error('Select the Pedro 3.0 export target');
  const issues = validateProject(project, 'export');
  const errors = issues.filter(issue => issue.severity === 'error');
  if (errors.length) throw new Error(errors.map(issue => `${issue.path} — ${issue.message}`).join('\n'));
  const resolved = resolvePedroProject(project);
  const warnings = [...issues.filter(issue => issue.severity === 'warning'), ...resolvedGeometryWarnings(resolved.motion).map(message => ({path: 'routine', severity: 'warning' as const, message}))];
  if (project.routine.steps.some(step => step.type === 'spline')) warnings.push({path:'routine', severity:'warning', message:'Legacy spline endpoint tangents were converted to cubic Bezier controls with chord/3 handle lengths; review the converted curve geometry.'});
  const pins = JSON.parse(await readFile(new URL('../../fixtures/pedro/pin.json', import.meta.url), 'utf8'));
  const templates = ['PlannedPedroAuto', 'PlannerPedroRobot', 'PlannerPedroLocalizer'];
  const hasDevices = hasEnabledDevices(project);
  const sources = await Promise.all(templates.map(async name => {
    let source = await readFile(new URL(`./templates/${name}.java`, import.meta.url), 'utf8');
    if (hasDevices && name === 'PlannedPedroAuto') {
      source = source.replace('try (PlannerPedroRobot robot =', 'try (PlannedDevices devices = new PlannedDevices(hardwareMap);\n             PlannerPedroRobot robot =')
        .replace('double[] values = PlannedPedroRoute.values();', 'double[] values = PlannedPedroRoute.values();\n            String[] deviceIds = PlannedPedroRoute.deviceIds();\n            String[] commands = PlannedPedroRoute.commands();')
        .replace('robot.localizer.captureBaseline();', 'devices.start();\n            robot.localizer.captureBaseline();')
        .replace('Path path = paths[pathIndex++];', 'Path path = paths[pathIndex];\n                    PlannedPedroRoute.MarkerCursor markers = new PlannedPedroRoute.MarkerCursor(path, PlannedPedroRoute.markers()[pathIndex++]);')
        .replace('double started = seconds();', 'double started = seconds();\n                    markers.advance(0, 0, this::running, marker -> devices.apply(marker.deviceId, marker.command, marker.value));')
        .replace('checkTimeout(started);', 'checkTimeout(started);\n                        markers.advance(robot.follower.pathIndex(), robot.follower.parametricCompletion(), this::running, marker -> devices.apply(marker.deviceId, marker.command, marker.value));')
        .replace('} else throw new IllegalArgumentException("Unsupported route operation");', '} else if (kinds[i] == 3) {\n                    if (running()) devices.apply(deviceIds[i], commands[i], values[i]);\n                } else throw new IllegalArgumentException("Unsupported route operation");');
    }
    return [name, source] as const;
  }));
  const trackingMath = await readFile(new URL('../export-roadrunner/templates/TrackingWheelMath.java', import.meta.url), 'utf8');
  return {
    ...deviceJavaFiles(project),
    ...Object.fromEntries(sources.map(([name, source]) => [`${javaDirectory}${name}.java`, source])),
    [`${javaDirectory}TrackingWheelMath.java`]: trackingMath,
    [`${javaDirectory}PlannedPedroRoute.java`]: generatePedroRoute(resolved.motion),
    [`${javaDirectory}PlannedPedroConfig.java`]: generateConfiguration(project),
    'project.ftcplan.json': serializeProject(project),
    'resolved-motion.json': canonicalJson(resolved, 2) + '\n',
    'manifest.json': JSON.stringify({ formatVersion: 1, backend: 'pedro-3.0', projectHash: projectHash(project), configurationHash: configurationHash(project), calibration: project.pedroCalibration?.provenance, dependencies: pins, warnings }, null, 2) + '\n',
    'INTEGRATION.md': `# Pedro 3.0.2 autonomous\n\n${warnings.length ? 'Export notes:\n'+warnings.map(warning => '- '+warning.message).join('\n')+'\n\n' : ''}Copy TeamCode into an FTC SDK project. Add Maven Central to repositories and implementation 'com.pedropathing:core:3.0.2' and implementation 'com.pedropathing:revhub:3.0.2' to TeamCode dependencies. The fixture compiles these exact classes against FTC SDK ${pins.ftcSdk} using the pinned quickstart infrastructure in manifest.json. No Road Runner runtime APIs are used by these generated classes.\n\nConfigure the hardware-map names in PlannedPedroConfig. Hub and port fields remain wiring notes. ${hasDevices ? "The configured drive and mechanism devices are owned by this OpMode." : "Only the four drive motors are powered."} Set the chassis pose origin at (${resolved.motion.start.x}, ${resolved.motion.start.y}) inches and heading ${resolved.motion.start.heading} radians before Start. Field coordinates stay centered, +X right, +Y up, heading counterclockwise from +X. Body coordinates are +x forward/+y left. No 72-inch translation is applied at runtime.\n\nAdjacent lines and cubic Bezier curves are one Pedro CompoundPath, with path skipping enabled so momentum continues through joins. Align endpoint tangents to achieve a smooth join. A wait, explicit relative turn or standalone device action ends that path block. Path markers keep the compound path intact and apply latched mechanism commands while following. Each marker uses a fraction of its own movement\'s geometric distance, converted with 256 sampled intervals on the real Pedro curve. The one-shot dispatcher polls actual follower segment and curve progress after each successful update; playback timestamps are estimates only. A marker at 0 runs before the first drive update. Pedro path skipping may advance to the next segment before the previous endpoint; any remaining markers on that segment run at that native transition. Put precision-critical actions before the transition and validate them on the robot. Markers at the same progress retain their saved order. Stop, timeout, or command failure prevents subsequent marker dispatch. Turns preserve the requested direction and full revolutions by tracking unwrapped IMU yaw. Stop, thread interruption, initialization failure, motion timeout, or route completion zeros the drive outputs.\n\nTracking-wheel localization accepts two or more nonparallel rolling directions. Each encoder reading is converted with that pod's decoded counts per wheel revolution and diameter. With pod angle a and position (x,y) relative to the configured pose origin, rotational travel is (-y*cos(a)+x*sin(a))*dHeading; this is subtracted before a least-squares translation solve. The same compensated observation determines body velocity. The IMU supplies rotation. Sensor devices are read without resetting encoders or changing their modes, directions, or power. A pod can use a drive motor's encoder connector by sharing that motor hardware-map name, but every pod needs a distinct encoder device. Encoder direction is relative to SDK FORWARD counts; the localizer removes operational motor direction before applying it. Without pods, all four drive encoders and the IMU are used with calibrated forward/lateral scales.\n\nPedro tuning provenance: **${project.pedroCalibration?.provenance}**. Example values are explicitly assumed, not measurements. Tune forward/strafe maximum speeds, natural deceleration, feedback, feedforward and braking coefficients on the robot. Pedro tuning is independent of Road Runner gains. Deceleration is capped to the smaller of the route limit and both measured natural decelerations, as required by Foresight. Angular velocity/acceleration limits describe desktop playback estimates; this follower does not guarantee those angular limits. Runtime timing comes from actual feedback and may differ from preview.\n\nThe desktop worker and generated route use the same pinned Pedro curve library and resolved geometry. That verifies geometry compatibility, not physical localization accuracy, collision avoidance, or hardware tuning.\n\n${hasDevices ? deviceIntegrationGuide : ""}`,
  };
}

export { exportPedroBundle as exportBundle };

import { CURVE_INTERVALS, roadRunnerSplinePoint } from '../geometry/curves.ts';
import { sampleCubic } from '../geometry/markers.ts';
import { headingDelta } from '../geometry/index.ts';
import type { PathMarker, Point, Pose, Project } from '../project/index.ts';
import { resolveProject, type CompilationResult, type DeviceEvent, type Operation, type Sample } from './index.ts';
import { resolvePedroProject, resolvedGeometryWarnings, type PedroMove, type PedroOperation } from './pedro.ts';

const MAX_STEPS = 1_000;
const MAX_SAMPLES = 100_000;
const MAX_MARKERS = 10_000;
const MAX_DURATION = 86_400;

export const BROWSER_PREVIEW_WARNING = 'Web playback estimates timing from nominal speeds. It does not run the Pedro follower or Road Runner motion profiles. Exported Java still uses the selected robot library.';

type MovingOperation = Extract<Operation, { type: 'line' | 'spline' }> | PedroMove;
type CurvePoint = Pose & { distance: number };

function finite(value: number, label: string): number {
  if (!Number.isFinite(value)) throw new Error(`${label} exceeds the browser preview's numeric range. Reduce the route coordinates, angles or duration.`);
  return value;
}

function cubic(start: Point, first: Point, second: Point, end: Point, t: number): Point {
  const u = 1 - t;
  return {
    x: u * u * u * start.x + 3 * u * u * t * first.x + 3 * u * t * t * second.x + t * t * t * end.x,
    y: u * u * u * start.y + 3 * u * u * t * first.y + 3 * u * t * t * second.y + t * t * t * end.y,
  };
}

function moveGeometry(operation: MovingOperation, start: Pose, sampleLine = false): CurvePoint[] {
  const end = 'end' in operation ? operation.end : operation;
  const intervals = operation.type === 'line' && !sampleLine ? 1 : CURVE_INTERVALS;
  let distance = 0, heading = start.heading;
  const points: CurvePoint[] = [];
  for (let index = 0; index <= intervals; index++) {
    const t = index / intervals;
    const point = operation.type === 'line'
      ? { x: start.x * (1 - t) + end.x * t, y: start.y * (1 - t) + end.y * t }
      : operation.type === 'spline'
        ? roadRunnerSplinePoint(start, end, operation.startTangent, operation.endTangent, t)
        : cubic(start, operation.controls[0], operation.controls[1], end, t);
    // Set exact endpoints so accumulated rounding cannot disconnect subsequent moves.
    if (index === 0) { point.x = start.x; point.y = start.y; }
    if (index === intervals) { point.x = end.x; point.y = end.y; }
    if ('headingMode' in operation) {
      if (operation.headingMode === 'linear') heading = operation.start.heading + t * (operation.end.heading - operation.start.heading);
      if (operation.headingMode === 'tangent') {
        const [first, second] = operation.controls, u = 1 - t;
        const dx = 3 * u * u * (first.x - start.x) + 6 * u * t * (second.x - first.x) + 3 * t * t * (end.x - second.x);
        const dy = 3 * u * u * (first.y - start.y) + 6 * u * t * (second.y - first.y) + 3 * t * t * (end.y - second.y);
        if (Math.hypot(dx, dy) > 1e-9) heading += headingDelta(heading, Math.atan2(dy, dx));
      }
    }
    for (const value of [point.x, point.y, heading]) finite(value, 'Path geometry');
    if (index > 0) {
      const previous = points[index - 1];
      distance = finite(distance + Math.hypot(point.x - previous.x, point.y - previous.y), 'Path length');
    }
    points.push({ ...point, heading, distance });
  }
  if (!(distance > 0)) throw new Error('Moving path must have positive geometric length. Move its endpoint or adjust its controls.');
  return points;
}

type ReversalBlock = { offset: number; length: number; startsAtRest: boolean; endsAtRest: boolean };

/** Distances run through the entire compound block so short moves next to a cusp can brake on the preceding move. */
function reversalBlocks(operations: PedroOperation[]): Map<number, ReversalBlock> {
  const blocks = new Map<number, ReversalBlock>();
  if (!operations.some(op => 'stopAtEnd' in op)) return blocks;
  let startsAtRest = false;
  for (let index = 0; index < operations.length;) {
    if (!('end' in operations[index])) {
      if (operations[index++].type === 'turn') startsAtRest = false;
      continue;
    }
    const begin = index;
    let endsAtRest = false;
    while (index < operations.length && 'end' in operations[index]) {
      const move = operations[index++] as PedroMove;
      if (move.stopAtEnd === 'reversal') { endsAtRest = true; break; }
    }
    if (startsAtRest || endsAtRest) {
      let length = 0;
      for (let child = begin; child < index; child++) {
        const move = operations[child] as PedroMove;
        blocks.set(child, { offset: length, length: 0, startsAtRest, endsAtRest });
        length += move.type === 'line' ? Math.hypot(move.end.x - move.start.x, move.end.y - move.start.y)
          : sampleCubic(move.start, move.controls[0], move.controls[1], move.end).length;
      }
      for (let child = begin; child < index; child++) blocks.get(child)!.length = length;
    }
    startsAtRest = endsAtRest;
  }
  return blocks;
}

// Elapsed time for this chord under v² = 2ad, measured from a mandatory stop.
function timeFromRest(distance: number, from: number, to: number, acceleration: number): number {
  if (distance <= 0) return 0;
  return 2 * distance / (Math.sqrt(2 * acceleration * Math.max(0, from)) + Math.sqrt(2 * acceleration * Math.max(0, to)));
}

function markerTime(points: CurvePoint[], times: number[], progress: number, startTime: number): number {
  if (progress === 0) return startTime;
  if (progress === 1) return times.at(-1)!;
  const target = progress * points.at(-1)!.distance;
  const index = points.findIndex(point => point.distance >= target);
  const before = Math.max(0, index - 1);
  const span = points[index].distance - points[before].distance;
  const fraction = span === 0 ? 0 : (target - points[before].distance) / span;
  return times[before] + fraction * (times[index] - times[before]);
}

function markerEvent(marker: PathMarker, stepIndex: number, time: number): DeviceEvent {
  return { time, markerId: marker.id, stepIndex, deviceId: marker.deviceId, command: marker.command,
    ...(marker.value === undefined ? {} : { value: marker.value }) };
}

/** Browser-only geometric playback. There is no server request, Java runtime, or
 * implicit replacement of the actual robot library in generated code. */
export function compileBrowserMotion(project: Project): CompilationResult {
  if (project.routine.steps.length > MAX_STEPS) throw new Error(`Web preview supports up to ${MAX_STEPS} route steps. Use the local app for larger projects.`);
  const markers = project.routine.steps.reduce((count, step) => count + ('x' in step ? step.markers?.length ?? 0 : 0), 0);
  if (markers > MAX_MARKERS) throw new Error(`Web preview supports up to ${MAX_MARKERS} path actions. Reduce the number of actions or use the local app.`);
  const pedro = project.exportTarget === 'pedro-3.0';
  const request = pedro ? resolvePedroProject(project) : resolveProject(project);
  const result: CompilationResult = {
    projectRevision: request.projectRevision, configurationRevision: request.configurationRevision,
    backend: pedro ? 'browser-pedro-3.0' : 'browser-roadrunner-1.0', timing: 'estimated',
    warnings: [BROWSER_PREVIEW_WARNING], duration: 0, pathLength: 0,
    samples: [{ time: 0, ...request.motion.start }], phases: [], deviceEvents: [], motionPaths: [],
  };
  const blocks = 'backend' in request ? reversalBlocks(request.motion.operations) : undefined;
  if ('backend' in request) result.warnings!.push(...resolvedGeometryWarnings(request.motion));
  if (!pedro && project.routine.steps.some(step => step.type === 'spline')) {
    result.warnings!.push('Road Runner splines use sampled quintic geometry in the web preview. Arc length and marker placement are approximate; use the local app for the real Road Runner trajectory preview.');
  }
  const last = () => result.samples.at(-1)!;
  const append = (sample: Sample) => {
    for (const value of [sample.time, sample.x, sample.y, sample.heading]) finite(value, 'Route');
    if (sample.time > MAX_DURATION) throw new Error('Web preview supports up to 24 hours of route time. Reduce waits or use the local app.');
    if (sample.time <= last().time) throw new Error('Route increments are too small to represent at this scale. Reduce the route duration or coordinates.');
    if (result.samples.length >= MAX_SAMPLES) throw new Error('Route exceeds the web preview sample limit. Simplify the route or use the local app.');
    result.samples.push(sample);
  };
  let trajectoryStart: number | undefined;
  const finishTrajectory = (reversal = false) => {
    if (trajectoryStart !== undefined) result.phases.push({ type: 'trajectory', startTime: trajectoryStart, endTime: last().time,
      ...(reversal ? {stopAtEnd: 'reversal' as const} : {}) });
    trajectoryStart = undefined;
  };
  for (const [index, operation] of request.motion.operations.entries()) {
    const before = last(), startTime = before.time;
    if (operation.type === 'line' || operation.type === 'spline' || operation.type === 'bezier') {
      trajectoryStart ??= startTime;
      const block = blocks?.get(index);
      const points = moveGeometry(operation, before, Boolean(block));
      const speed = operation.speedLimit ?? request.motion.constraints.maxWheelVel;
      const times: number[] = [];
      let previousDistance = block?.offset ?? 0;
      for (const point of points) {
        const previous = last();
        const chord = Math.hypot(point.x - previous.x, point.y - previous.y);
        const distance = (block?.offset ?? 0) + point.distance;
        const elapsed = Math.max(chord / speed, Math.abs(point.heading - previous.heading) / request.motion.constraints.maxAngVel,
          block?.startsAtRest ? timeFromRest(chord, previousDistance, distance, project.limits.maxProfileAccel) : 0,
          block?.endsAtRest ? timeFromRest(chord, block.length - previousDistance, block.length - distance, -project.limits.minProfileAccel) : 0);
        previousDistance = distance;
        if (elapsed > 0) append({ time: previous.time + elapsed, x: point.x, y: point.y, heading: point.heading });
        times.push(last().time);
      }
      const length = points.at(-1)!.distance;
      result.pathLength = finite(result.pathLength! + length, 'Route length');
      const stepIndex = operation.stepIndex ?? index;
      // Repeated coordinates at a sampled stationary point must not create repeated
      // progress values in marker metadata. The route samples retain any heading change.
      result.motionPaths!.push({ stepIndex, samples: points.filter((point, pointIndex) =>
        pointIndex === 0 || point.distance > points[pointIndex - 1].distance).map(point => ({
        progress: point.distance / length, x: point.x, y: point.y,
      })) });
      for (const marker of [...(operation.markers ?? [])].sort((a, b) => a.progress - b.progress)) {
        result.deviceEvents!.push(markerEvent(marker, stepIndex, markerTime(points, times, marker.progress, startTime)));
      }
      if ('stopAtEnd' in operation && operation.stopAtEnd === 'reversal') {
        last().targetSpeed = 0;
        finishTrajectory(true);
      }
      continue;
    }
    finishTrajectory();
    if (operation.type === 'turn') {
      const duration = finite(Math.abs(operation.angle) / request.motion.constraints.maxAngVel, 'Turn duration');
      // Do not wrap relative turns. Limit angular distance per sample for playback.
      const intervals = Math.max(1, Math.ceil(Math.abs(operation.angle) / (Math.PI / 8)));
      if (intervals > MAX_SAMPLES - result.samples.length) throw new Error('Turn is too large for web preview. Reduce the angle or use the local app.');
      for (let sample = 1; sample <= intervals; sample++) {
        const fraction = sample / intervals;
        append({ time: startTime + fraction * duration, x: before.x, y: before.y,
          heading: before.heading + fraction * operation.angle });
      }
    } else if (operation.type === 'wait') {
      append({ ...before, time: startTime + operation.seconds });
    } else if (operation.type === 'device') {
      const { type: _, ...command } = operation;
      result.deviceEvents!.push({ ...command, time: startTime });
    } else throw new Error('Unsupported web preview operation.');
    result.phases.push({ type: operation.type, startTime, endTime: last().time });
  }
  finishTrajectory();
  result.duration = last().time;
  return result;
}

import { headingDelta } from './index.ts';
import type { Project, Point } from '../project/schema.ts';

export const CURVE_INTERVALS = 256;

/** Quintic Hermite with zero second derivatives at each end. The pinned RR 1.0.1
 * builder scales endpoint first derivatives by chord length before arc reparameterization.
 * We sample that geometric contract; this is not Road Runner's motion-profile solver.
 * https://maven.brott.dev/com/acmerobotics/roadrunner/core/1.0.1/core-1.0.1-sources.jar */
export function roadRunnerSplinePoint(start: Point, end: Point, startTangent: number, endTangent: number, t: number): Point {
  const chord = Math.hypot(end.x - start.x, end.y - start.y);
  const t2 = t * t, t3 = t2 * t, t4 = t3 * t, t5 = t4 * t;
  const endWeight = 10 * t3 - 15 * t4 + 6 * t5;
  const startSlopeWeight = t - 6 * t3 + 8 * t4 - 3 * t5;
  const endSlopeWeight = -4 * t3 + 7 * t4 - 3 * t5;
  return {
    x: start.x * (1 - endWeight) + end.x * endWeight + chord * (Math.cos(startTangent) * startSlopeWeight + Math.cos(endTangent) * endSlopeWeight),
    y: start.y * (1 - endWeight) + end.y * endWeight + chord * (Math.sin(startTangent) * startSlopeWeight + Math.sin(endTangent) * endSlopeWeight),
  };
}

/** Sample the same quintic as the web preview when deriving a nominal travel speed. */
export function roadRunnerSplineLength(start: Point, end: Point, startTangent: number, endTangent: number): number {
  let length = 0, previous = start;
  for (let i = 1; i <= CURVE_INTERVALS; i++) {
    const point = roadRunnerSplinePoint(start, end, startTangent, endTangent, i / CURVE_INTERVALS);
    length += Math.hypot(point.x - previous.x, point.y - previous.y);
    previous = point;
  }
  return length;
}

function quadraticRoots(a: number, b: number, c: number): number[] {
  const scale = Math.max(Math.abs(a), Math.abs(b), Math.abs(c));
  if (scale === 0) return [];
  a /= scale; b /= scale; c /= scale;
  if (Math.abs(a) < 1e-14) return Math.abs(b) < 1e-14 ? [] : [-c / b];
  const discriminant = b * b - 4 * a * c;
  if (discriminant < -1e-14) return [];
  const root = Math.sqrt(Math.max(0, discriminant));
  const q = -0.5 * (b + (b < 0 ? -root : root));
  return q === 0 ? [-b / (2 * a)] : [q / a, c / q];
}

// A cubic is monotone between its derivative's roots, so each interval contains
// at most one crossing. Including the interval boundaries retains repeated roots.
function cubicRootsInsideUnitInterval(coefficients: number[]): number[] {
  const scale = Math.max(...coefficients.map(Math.abs));
  if (scale === 0) return [0.5];
  const [a, b, c, d] = coefficients.map(value => value / scale);
  const value = (t: number) => ((a * t + b) * t + c) * t + d;
  const boundaries = [0, ...quadraticRoots(3 * a, 2 * b, c).filter(t => t > 0 && t < 1), 1].sort((x, y) => x - y);
  const roots = boundaries.filter(t => t > 0 && t < 1 && Math.abs(value(t)) < 1e-12);
  for (let index = 1; index < boundaries.length; index++) {
    let left = boundaries[index - 1], right = boundaries[index];
    const leftValue = value(left);
    if (leftValue * value(right) >= 0) continue;
    for (let iteration = 0; iteration < 64; iteration++) {
      const middle = (left + right) / 2;
      if (value(middle) * leftValue > 0) left = middle;
      else right = middle;
    }
    roots.push((left + right) / 2);
  }
  return roots;
}

/** Locate an interior zero/near-zero tangent, which the Pedro follower cannot track reliably. */
export function cubicStationaryParameter(start: Point, control1: Point, control2: Point, end: Point): number | undefined {
  const points = [start, control1, control2, end];
  // Normalize before subtraction so finite but extreme imported coordinates cannot overflow.
  const worldScale = Math.max(1, ...points.flatMap(point => [Math.abs(point.x), Math.abs(point.y)]));
  const differences = points.slice(1).map((point, index) => ({
    x: point.x / worldScale - points[index].x / worldScale,
    y: point.y / worldScale - points[index].y / worldScale,
  }));
  const controlScale = Math.max(...differences.map(point => Math.hypot(point.x, point.y)));
  if (controlScale === 0) return 0.5;
  const [first, middle, last] = differences.map(point => ({x: point.x / controlScale, y: point.y / controlScale}));
  const a = {x: first.x - 2 * middle.x + last.x, y: first.y - 2 * middle.y + last.y};
  const b = {x: 2 * (middle.x - first.x), y: 2 * (middle.y - first.y)};
  const c = first;
  const dot = (left: Point, right: Point) => left.x * right.x + left.y * right.y;
  // Minima of squared tangent speed occur where v(t) dot v'(t) = 0.
  const candidates = cubicRootsInsideUnitInterval([2 * dot(a, a), 3 * dot(a, b), dot(b, b) + 2 * dot(a, c), dot(b, c)]);
  const tolerance = Math.max(1e-8, 1e-6 / worldScale / controlScale);
  return candidates.find(t => Math.hypot((a.x * t + b.x) * t + c.x, (a.y * t + b.y) * t + c.y) <= tolerance);
}

export interface PedroJoin {
  incomingIndex: number;
  outgoingIndex: number;
  position: Point;
  travelChange: number;
  headingChange: number;
  reversal: boolean;
}

/** Compare one-sided travel tangents independently of the commanded chassis heading. */
export function pedroJoins(routine: Project['routine']): Map<number, PedroJoin> {
  const joins = new Map<number, PedroJoin>();
  let start: Point = routine.start, heading = routine.start.heading;
  let previous: { index: number; tangent: number } | undefined;
  routine.steps.forEach((step, index) => {
    if (!('x' in step)) {
      if (step.type === 'turn') {
        heading += step.angle;
        previous = undefined;
      }
      return;
    }
    const line = Math.atan2(step.y - start.y, step.x - start.x);
    const incoming = step.type === 'bezier' ? Math.atan2(step.control1.y - start.y, step.control1.x - start.x)
      : step.type === 'spline' ? step.startTangent : line;
    const outgoing = step.type === 'bezier' ? Math.atan2(step.y - step.control2.y, step.x - step.control2.x)
      : step.type === 'spline' ? step.endTangent : line;
    const tangentHeading = step.type === 'bezier' && step.headingMode === 'tangent';
    if (previous) {
      const travelChange = Math.abs(headingDelta(previous.tangent, incoming));
      // A one-degree tolerance accommodates handles placed or rounded in the field editor.
      const reversal = travelChange >= Math.PI * 179 / 180;
      // Holds and mechanism commands preserve the physical reversal, even when the two
      // drives already form separate blocks. Ordinary turn-at-rest corners need no warning.
      if (reversal || previous.index + 1 === index) {
        joins.set(previous.index, {incomingIndex: previous.index, outgoingIndex: index, position: start, travelChange,
          headingChange: tangentHeading ? headingDelta(heading, incoming) : 0, reversal});
      }
    }
    previous = {index, tangent: outgoing};
    if (tangentHeading) heading = outgoing;
    else if (step.type === 'bezier' && step.headingMode === 'linear') heading = step.endHeading ?? heading;
    start = step;
  });
  return joins;
}

export function pedroJoinNotice(join: PedroJoin): string | undefined {
  const angle = (radians: number) => Number((radians * 180 / Math.PI).toFixed(2));
  const { x, y } = join.position;
  const location = `Steps ${join.incomingIndex + 1} → ${join.outgoingIndex + 1} at (${Number(x.toFixed(3))}, ${Number(y.toFixed(3))}) in`;
  const changes = `Travel changes ${angle(join.travelChange)}°, chassis heading changes ${angle(join.headingChange)}°.`;
  if (join.reversal) return `${location}. ${changes} Pedro brakes and settles before the return leg. For a rolling turn, reshape the curves to join along a common tangent.`;
  if (join.travelChange > 0.05) return `${location}. ${changes} Adjacent path tangents differ. Adjust curve handles or use Smooth join for a smoother transition.`;
  if (Math.abs(join.headingChange) > 1e-5) return `${location}. ${changes} Neighboring paths have a heading discontinuity. Align their heading modes or insert a turn.`;
}

export function moveRoutePoint(project: Project, index: number, x: number, y: number) {
  const target = index === -1 ? project.routine.start : project.routine.steps[index];
  if (!('x' in target)) return;
  const dx = x - target.x, dy = y - target.y;
  target.x = x;
  target.y = y;
  if ('type' in target && target.type === 'bezier') {
    target.control2.x += dx;
    target.control2.y += dy;
  }
  const next = project.routine.steps.slice(index + 1).find(step => 'x' in step);
  if (next?.type === 'bezier') {
    next.control1.x += dx;
    next.control1.y += dy;
  }
}

export function smoothBezierJoin(project: Project, index: number) {
  const step = project.routine.steps[index];
  if (step?.type !== 'bezier') return;
  let start: Point = project.routine.start;
  let bodyHeading = project.routine.start.heading;
  let direction = bodyHeading;
  for (const previous of project.routine.steps.slice(0, index)) {
    if (previous.type === 'turn' || previous.type === 'wait' || previous.type === 'device') {
      if (previous.type === 'turn') bodyHeading += previous.angle;
      // A stopped block has no travel tangent to join. Start in the robot's current direction.
      direction = bodyHeading;
      continue;
    }
    if (previous.type === 'bezier') {
      direction = Math.atan2(previous.y - previous.control2.y, previous.x - previous.control2.x);
      if (previous.headingMode === 'linear') bodyHeading = previous.endHeading ?? bodyHeading;
      if (previous.headingMode === 'tangent') bodyHeading = direction;
    }
    if (previous.type === 'line') direction = Math.atan2(previous.y - start.y, previous.x - start.x);
    if (previous.type === 'spline') direction = previous.endTangent;
    if ('x' in previous) start = previous;
  }
  const length = Math.max(1, Math.hypot(step.control1.x - start.x, step.control1.y - start.y));
  step.control1 = { x: start.x + Math.cos(direction) * length, y: start.y + Math.sin(direction) * length };
}

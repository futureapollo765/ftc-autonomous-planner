import type { Point, Project } from '../project/schema.ts';

export type MarkerPathSample = Point & { progress: number };
export type CompiledMarkerPath = { stepIndex: number; samples: MarkerPathSample[] };
export type MarkerPath = CompiledMarkerPath & { approximate: boolean };
export type PathLocation = MarkerPathSample & { stepIndex: number; distance: number };

const clamp = (value: number) => Math.max(0, Math.min(1, value));

function usableSamples(samples: MarkerPathSample[]): boolean {
  return samples.length >= 2 && samples[0].progress === 0 && samples.at(-1)!.progress === 1 &&
    samples.every((point, index) => [point.progress, point.x, point.y].every(Number.isFinite) &&
      (index === 0 || point.progress > samples[index - 1].progress));
}

export function sampleCubic(start: Point, first: Point, second: Point, end: Point) {
  let length = 0;
  const points = Array.from({ length: 257 }, (_, index) => {
    const t = index / 256, u = 1 - t;
    return {
      x: u * u * u * start.x + 3 * u * u * t * first.x + 3 * u * t * t * second.x + t * t * t * end.x,
      y: u * u * u * start.y + 3 * u * u * t * first.y + 3 * u * t * t * second.y + t * t * t * end.y,
      progress: 0,
    };
  });
  for (let index = 1; index < points.length; index++) {
    length += Math.hypot(points[index].x - points[index - 1].x, points[index].y - points[index - 1].y);
    points[index].progress = length;
  }
  const samples = Number.isFinite(length) && length > 0
    ? points.map(point => ({ ...point, progress: point.progress / length })) : [];
  return { length, samples };
}

export function pedroCurveControls(start: Point, step: Extract<Project['routine']['steps'][number], { type: 'bezier' | 'spline' }>): [Point, Point] {
  if (step.type === 'bezier') return [step.control1, step.control2];
  const handle = Math.hypot(step.x - start.x, step.y - start.y) / 3;
  return [
    { x: start.x + Math.cos(step.startTangent) * handle, y: start.y + Math.sin(step.startTangent) * handle },
    { x: step.x - Math.cos(step.endTangent) * handle, y: step.y - Math.sin(step.endTangent) * handle },
  ];
}

/** Actual backend paths win; offline curves use a clearly approximate chord-distance lookup. */
export function markerPaths(project: Project, compiledPaths: readonly CompiledMarkerPath[] = []): MarkerPath[] {
  const compiled = new Map(compiledPaths.map(path => [path.stepIndex, path]));
  const paths: MarkerPath[] = [];
  let start: Point = project.routine.start;
  project.routine.steps.forEach((step, stepIndex) => {
    if (!('x' in step)) return;
    const actual = compiled.get(stepIndex);
    if (actual && usableSamples(actual.samples)) {
      paths.push({ ...actual, approximate: false });
    } else if (step.type === 'line') {
      if (Math.hypot(step.x - start.x, step.y - start.y) > 0) {
        paths.push({ stepIndex, approximate: false, samples: [{ ...start, progress: 0 }, { x: step.x, y: step.y, progress: 1 }] });
      }
    } else {
      const [first, second] = pedroCurveControls(start, step);
      const { samples } = sampleCubic(start, first, second, step);
      if (samples.length) paths.push({ stepIndex, samples, approximate: true });
    }
    start = step;
  });
  return paths;
}

/** Interpolate a fraction of local geometric distance, not Bezier parameter or elapsed time. */
export function pathMarkerPosition(paths: readonly CompiledMarkerPath[], stepIndex: number, progress: number): Point | undefined {
  const samples = paths.find(path => path.stepIndex === stepIndex)?.samples;
  if (!samples?.length || !Number.isFinite(progress)) return undefined;
  const target = clamp(progress);
  const index = samples.findIndex(sample => sample.progress >= target);
  if (index <= 0) {
    const point = index === -1 ? samples.at(-1)! : samples[0];
    return { x: point.x, y: point.y };
  }
  const before = samples[index - 1], after = samples[index];
  const span = after.progress - before.progress;
  const fraction = span <= 0 ? 0 : (target - before.progress) / span;
  return { x: before.x + (after.x - before.x) * fraction, y: before.y + (after.y - before.y) * fraction };
}

/** The attached move/progress wins geometric ties at crossings and shared endpoints. */
export function nearestPathPoint(paths: readonly CompiledMarkerPath[], point: Point,
  preferred: { stepIndex?: number; progress?: number } = {}): PathLocation | undefined {
  if (![point.x, point.y].every(Number.isFinite)) return undefined;
  let best: PathLocation | undefined;
  const rank = (candidate: PathLocation) => candidate.stepIndex === preferred.stepIndex
    ? Math.abs(candidate.progress - (preferred.progress ?? candidate.progress)) : 2;
  for (const path of paths) {
    for (let index = 1; index < path.samples.length; index++) {
      const a = path.samples[index - 1], b = path.samples[index];
      const dx = b.x - a.x, dy = b.y - a.y;
      const squaredLength = dx * dx + dy * dy;
      if (!Number.isFinite(squaredLength) || squaredLength <= 0) continue;
      const fraction = clamp(((point.x - a.x) * dx + (point.y - a.y) * dy) / squaredLength);
      const x = a.x + fraction * dx, y = a.y + fraction * dy;
      const candidate = { stepIndex: path.stepIndex, progress: clamp(a.progress + fraction * (b.progress - a.progress)),
        x, y, distance: Math.hypot(x - point.x, y - point.y) };
      if (!Number.isFinite(candidate.distance)) continue;
      if (!best || candidate.distance < best.distance - 1e-8 ||
        (Math.abs(candidate.distance - best.distance) <= 1e-8 && rank(candidate) < rank(best))) best = candidate;
    }
  }
  return best;
}

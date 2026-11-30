import { configurationHash, projectHash, validateProject, type Project, type Pose, type Point } from '../project/index.ts';
import { moveSpeedLimit, moveTravelLength } from '../project/timing.ts';
import { pedroJoins } from '../geometry/curves.ts';
import { pedroCurveControls } from '../geometry/markers.ts';
import { headingDelta } from '../geometry/index.ts';
import type { DeviceOperation } from './index.ts';

export type PedroMove = {
  type: 'line' | 'bezier';
  start: Pose;
  end: Pose;
  controls: Point[];
  headingMode: 'constant' | 'linear' | 'tangent';
  speedLimit?: number;
  stopAtEnd?: 'reversal';
  stepIndex?: number;
  markers?: NonNullable<Extract<Project['routine']['steps'][number], { type: 'line' }>['markers']>;
};
export type PedroOperation = PedroMove | { type: 'turn'; angle: number } | { type: 'wait'; seconds: number } | DeviceOperation;
export type ResolvedPedroMotion = {
  units: { distance: 'inches'; angle: 'radians'; time: 'seconds' };
  start: Pose;
  constraints: Project['limits'];
  operations: PedroOperation[];
};
export type PedroCompilationRequest = {
  backend: 'pedro-3.0';
  projectRevision: string;
  configurationRevision: string;
  motion: ResolvedPedroMotion;
};

/** Robot heading continuity is separate from continuity of the curve's travel tangent. */
export function resolvedGeometryWarnings(motion: ResolvedPedroMotion): string[] {
  const warnings = new Set<string>();
  let heading = motion.start.heading;
  let adjacentMove = false;
  for (const operation of motion.operations) {
    if (operation.type === 'turn') {
      heading += operation.angle;
      adjacentMove = false;
    } else if (operation.type === 'wait' || operation.type === 'device') {
      adjacentMove = false;
    } else {
      const toward = operation.type === 'bezier' ? operation.controls[0] : operation.end;
      const initialHeading = operation.headingMode === 'tangent'
        ? Math.atan2(toward.y - operation.start.y, toward.x - operation.start.x)
        : operation.start.heading;
      if (Math.abs(headingDelta(heading, initialHeading)) > 1e-5) {
        warnings.add(adjacentMove
          ? 'Neighboring paths have a heading discontinuity. Align their heading modes or insert a turn.'
          : 'A path begins with a heading discontinuity. Align its heading or add a turn before following.');
      }
      heading = operation.end.heading;
      adjacentMove = true;
    }
  }
  return [...warnings];
}

// Retain tangent winding in the project's unwrapped heading convention. Pedro wraps its
// Pose headings, so this state also defines the starting heading of later explicit turns.
function tangentEndHeading(start: Pose, end: Point, controls: Point[]): number {
  const [a, b] = controls;
  let heading = start.heading;
  for (let index = 0; index <= 256; index++) {
    const t = index / 256;
    const u = 1 - t;
    const dx = 3 * u * u * (a.x - start.x) + 6 * u * t * (b.x - a.x) + 3 * t * t * (end.x - b.x);
    const dy = 3 * u * u * (a.y - start.y) + 6 * u * t * (b.y - a.y) + 3 * t * t * (end.y - b.y);
    if (Math.hypot(dx, dy) > 1e-9) heading += headingDelta(heading, Math.atan2(dy, dx));
  }
  return heading;
}

export function resolvePedroProject(project: Project): PedroCompilationRequest {
  const errors = validateProject(project, 'preview').filter(issue => issue.severity === 'error');
  if (errors.length) throw new Error(errors.map(issue => `${issue.path} — ${issue.message}`).join('\n'));
  let previous = { ...project.routine.start };
  const joins = pedroJoins(project.routine);
  const operations: PedroOperation[] = project.routine.steps.map((step, stepIndex) => {
    if (step.type === 'turn') {
      previous = { ...previous, heading: previous.heading + step.angle };
      return { ...step };
    }
    if (step.type === 'wait' || step.type === 'device') return { ...step };
    const start = { ...previous };
    const controls = step.type === 'line' ? [] : pedroCurveControls(start, step);
    let headingMode: PedroMove['headingMode'] = 'constant';
    let endHeading = previous.heading;
    if (step.type === 'bezier') {
      headingMode = step.headingMode;
      if (headingMode === 'linear') endHeading += headingDelta(previous.heading, step.endHeading ?? previous.heading);
      if (headingMode === 'tangent') endHeading = tangentEndHeading(previous, step, controls);
    }
    const speedLimit = step.timing && moveSpeedLimit(step.timing,
      moveTravelLength(start, step, project.exportTarget), project.limits.maxWheelVel);
    previous = { x: step.x, y: step.y, heading: endHeading };
    return { type: step.type === 'line' ? 'line' : 'bezier', start, end: { ...previous }, controls, headingMode, stepIndex,
      ...(joins.get(stepIndex)?.reversal ? { stopAtEnd: 'reversal' as const } : {}),
      ...(speedLimit === undefined ? {} : { speedLimit }),
      ...(step.markers?.length ? { markers: step.markers.map(marker => ({ ...marker })) } : {}) };
  });
  return {
    backend: 'pedro-3.0', projectRevision: projectHash(project), configurationRevision: configurationHash(project),
    motion: { units: { distance: 'inches', angle: 'radians', time: 'seconds' }, start: { ...project.routine.start }, constraints: { ...project.limits }, operations },
  };
}

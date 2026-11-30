import { roadRunnerSplineLength } from "../geometry/curves.ts";
import { moveSpeedLimit } from "../project/timing.ts";
import {
  configurationHash,
  projectHash,
  validateProject,
  type Project,
  type PathMarker,
} from "../project/index.ts";

export type Sample = { time: number; x: number; y: number; heading: number; targetSpeed?: number };
export type DeviceOperation = {
  type: "device";
  deviceId: string;
  command: "power" | "velocity" | "position" | "stop";
  value?: number;
};
export type DeviceEvent = Omit<DeviceOperation, "type"> & { time: number; markerId?: string; stepIndex?: number };
export type MoveMarkers = { markers?: PathMarker[]; stepIndex?: number };
type RoadRunnerMove = MoveMarkers & { speedLimit?: number };
export type MotionPath = { stepIndex: number; samples: { progress: number; x: number; y: number }[] };
export type Operation =
  | ({ type: "line"; x: number; y: number; tangent: number } & RoadRunnerMove)
  | ({
      type: "spline";
      x: number;
      y: number;
      startTangent: number;
      endTangent: number;
    } & RoadRunnerMove)
  | { type: "turn"; angle: number }
  | { type: "wait"; seconds: number }
  | DeviceOperation;
export type ResolvedMotion = {
  units: { distance: "inches"; angle: "radians"; time: "seconds" };
  start: Project["routine"]["start"];
  constraints: Project["limits"] & {
    effectiveTrackWidth: number;
    lateralMultiplier: number;
  };
  operations: Operation[];
};
export type CompilationRequest = {
  projectRevision: string;
  configurationRevision: string;
  motion: ResolvedMotion;
};
export type MotionPhase = {
  type: "trajectory" | "turn" | "wait" | "device";
  startTime: number;
  endTime: number;
  stopAtEnd?: "reversal";
};
export type CompilationResult = {
  projectRevision: string;
  configurationRevision: string;
  duration: number;
  backend?: string;
  timing?: "estimated" | "commanded";
  warnings?: string[];
  pathLength?: number;
  samples: Sample[];
  phases: MotionPhase[];
  deviceEvents?: DeviceEvent[];
  motionPaths?: MotionPath[];
};

export function resolveProject(project: Project): CompilationRequest {
  const errors = validateProject(project, "preview").filter(
    (issue) => issue.severity === "error",
  );
  if (errors.length)
    throw new Error(
      errors.map((issue) => `${issue.path} — ${issue.message}`).join("\n"),
    );
  let previous = project.routine.start;
  const operations: Operation[] = project.routine.steps.map((step, stepIndex) => {
    if (step.type === "line" || step.type === "spline") {
      const start = previous;
      previous = { ...previous, x: step.x, y: step.y };
      const { timing, ...move } = step;
      const dx = step.x - start.x, dy = step.y - start.y;
      const length = timing?.mode === "duration" && step.type === "spline"
        ? roadRunnerSplineLength(start, step, step.startTangent, step.endTangent)
        : Math.hypot(dx, dy);
      const override = timing ? { speedLimit: moveSpeedLimit(timing, length, project.limits.maxWheelVel) } : {};
      // JSON saves either signed zero as 0. Resolve its geometric tangent consistently.
      if (move.type === "line") return { ...move, tangent: Math.atan2(dy === 0 ? 0 : dy, dx), stepIndex, ...override };
      return { ...move, stepIndex, ...override };
    }
    if (step.type === "turn")
      previous = { ...previous, heading: previous.heading + step.angle };
    if (step.type === "bezier") throw new Error("Bezier curves require the Pedro backend.");
    return { ...step };
  });
  return {
    projectRevision: projectHash(project),
    configurationRevision: configurationHash(project),
    motion: {
      units: { distance: "inches", angle: "radians", time: "seconds" },
      start: { ...project.routine.start },
      constraints: {
        ...project.limits,
        effectiveTrackWidth: project.calibration.effectiveTrackWidth!,
        lateralMultiplier:
          project.calibration.inPerTick! /
          project.calibration.lateralInPerTick!,
      },
      operations,
    },
  };
}

export function matchingResult(
  request: Pick<CompilationRequest, "projectRevision" | "configurationRevision">,
  result: Pick<CompilationResult, "projectRevision" | "configurationRevision">,
): boolean {
  return (
    request.projectRevision === result.projectRevision &&
    request.configurationRevision === result.configurationRevision
  );
}

export function poseAt(samples: Sample[], time: number): Sample | undefined {
  if (!samples.length) return undefined;
  const index = samples.findIndex((point) => point.time >= time);
  if (index === -1) return samples[samples.length - 1];
  if (index === 0 || time === samples[index].time) return samples[index];
  const a = samples[index - 1],
    b = samples[index];
  const fraction = b.time === a.time ? 1 : (time - a.time) / (b.time - a.time);
  return {
    time,
    x: a.x + (b.x - a.x) * fraction,
    y: a.y + (b.y - a.y) * fraction,
    heading: a.heading + (b.heading - a.heading) * fraction,
  };
}

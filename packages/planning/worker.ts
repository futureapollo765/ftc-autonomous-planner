import { spawn } from "node:child_process";
import { fileURLToPath } from "node:url";
import {
  matchingResult,
  type CompilationRequest,
  type CompilationResult,
  type DeviceEvent,
} from "./index.ts";
import type { PedroCompilationRequest } from "./pedro.ts";
const roadRunnerWorker = fileURLToPath(
  new URL("../../jvm/roadrunner-worker/worker.mjs", import.meta.url),
);

function hasValidTimeline(result: CompilationResult): boolean {
  if (
    !Number.isFinite(result.duration) ||
    result.duration < 0 ||
    !Array.isArray(result.samples) ||
    !Array.isArray(result.phases) ||
    result.samples[0]?.time !== 0 ||
    result.samples.at(-1)?.time !== result.duration
  ) {
    return false;
  }
  const samplesValid = result.samples.every(
    (sample, index, samples) =>
      sample &&
      [sample.time, sample.x, sample.y, sample.heading].every(
        Number.isFinite,
      ) &&
      (index === 0 || sample.time > samples[index - 1].time),
  );
  return (
    samplesValid &&
    (result.phases.at(-1)?.endTime ?? 0) === result.duration &&
    result.phases.every(
      (phase, index, phases) =>
        phase &&
        ["trajectory", "turn", "wait", "device"].includes(phase.type) &&
        phase.startTime === (index === 0 ? 0 : phases[index - 1].endTime) &&
        Number.isFinite(phase.endTime) &&
        phase.endTime >= phase.startTime &&
        (phase.type !== "device" || phase.endTime === phase.startTime),
    )
  );
}

function hasMatchingDeviceEvents(request: CompilationRequest | PedroCompilationRequest, result: CompilationResult): boolean {
  const expected = [...request.motion.operations].flatMap<Omit<DeviceEvent, "time">>((operation, index) => {
    if (operation.type === "device") return [{ ...operation, markerId: undefined, stepIndex: undefined }];
    if (operation.type === "line" || operation.type === "spline" || operation.type === "bezier") {
      return [...(operation.markers ?? [])].sort((a, b) => a.progress - b.progress).map(marker => ({
        ...marker, type: "device" as const, markerId: marker.id, stepIndex: operation.stepIndex ?? index,
      }));
    }
    return [];
  });
  const events = result.deviceEvents ?? [];
  const standalone = events.filter(event => event?.markerId === undefined);
  const phases = result.phases.filter(phase => phase.type === "device");
  return Array.isArray(events) && events.length === expected.length && phases.length === standalone.length &&
    standalone.every((event, index) => event.time === phases[index].startTime) &&
    events.every((event, index) => {
      const command = expected[index];
      return event && Number.isFinite(event.time) && event.time >= 0 && event.time <= result.duration &&
        (index === 0 || event.time >= events[index - 1].time) &&
        event.markerId === command.markerId && event.stepIndex === command.stepIndex &&
        event.deviceId === command.deviceId && event.command === command.command &&
        (event.command === "stop" ? event.value === undefined || event.value === 0 :
          Number.isFinite(event.value) && event.value === command.value);
    });
}

function hasMatchingMotionPaths(request: CompilationRequest | PedroCompilationRequest, result: CompilationResult): boolean {
  const moves = [...request.motion.operations].flatMap((operation, index) =>
    operation.type === "line" || operation.type === "spline" || operation.type === "bezier"
      ? [{ stepIndex: operation.stepIndex ?? index, end: "end" in operation ? operation.end : operation }] : []);
  const paths = result.motionPaths ?? [];
  let previous = request.motion.start;
  return Array.isArray(paths) && paths.length === moves.length && paths.every((path, index) => {
    const move = moves[index];
    if (!path || path.stepIndex !== move.stepIndex || !Array.isArray(path.samples) || path.samples.length < 2) return false;
    const first = path.samples[0], last = path.samples.at(-1)!;
    const valid = first?.progress === 0 && last?.progress === 1 &&
      Math.hypot(first.x - previous.x, first.y - previous.y) < 1e-6 &&
      Math.hypot(last.x - move.end.x, last.y - move.end.y) < 1e-6 &&
      path.samples.every((sample, sampleIndex) => sample &&
        [sample.progress, sample.x, sample.y].every(Number.isFinite) && sample.progress >= 0 && sample.progress <= 1 &&
        (sampleIndex === 0 || sample.progress > path.samples[sampleIndex - 1].progress));
    previous = { ...previous, x: move.end.x, y: move.end.y };
    return valid;
  });
}

export function compileMotion(
  request: CompilationRequest | PedroCompilationRequest,
  signal?: AbortSignal,
): Promise<CompilationResult> {
  const workerPath = "backend" in request && request.backend === "pedro-3.0"
    ? fileURLToPath(new URL("../../jvm/pedro-worker/worker.mjs", import.meta.url)) : roadRunnerWorker;
  return new Promise((resolve, reject) => {
    const process = spawn("node", [workerPath], {
      stdio: ["pipe", "pipe", "pipe"],
      signal,
    });
    let output = "",
      errors = "";
    const timer = setTimeout(() => {
      process.kill();
      reject(
        new Error(
          "Motion worker timed out after 120 seconds. Check Java and dependency access.",
        ),
      );
    }, 120_000);
    process.stdout.on("data", (data) => {
      output += data;
    });
    process.stderr.on("data", (data) => {
      errors += data;
    });
    process.on("error", (error) => {
      clearTimeout(timer);
      reject(error);
    });
    process.on("close", (code) => {
      clearTimeout(timer);
      if (code !== 0)
        return reject(new Error(errors || `Worker exited with status ${code}`));
      try {
        const result = JSON.parse(output) as CompilationResult;
        if (!result || !hasValidTimeline(result))
          throw new Error("Invalid motion worker timeline.");
        if (!hasMatchingDeviceEvents(request, result))
          throw new Error("Motion worker returned inconsistent device actions.");
        if (!hasMatchingMotionPaths(request, result))
          throw new Error("Motion worker returned inconsistent path geometry.");
        if (!matchingResult(request, result))
          throw new Error(
            "Worker returned a stale project or configuration revision.",
          );
        resolve(result);
      } catch (error) {
        reject(error);
      }
    });
    process.stdin.on("error", () => {});
    process.stdin.end(JSON.stringify(request));
  });
}

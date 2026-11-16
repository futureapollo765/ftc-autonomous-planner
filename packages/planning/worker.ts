import { spawn } from "node:child_process";
import { fileURLToPath } from "node:url";
import {
  matchingResult,
  type CompilationRequest,
  type CompilationResult,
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
        ["trajectory", "turn", "wait"].includes(phase.type) &&
        phase.startTime === (index === 0 ? 0 : phases[index - 1].endTime) &&
        Number.isFinite(phase.endTime) &&
        phase.endTime >= phase.startTime,
    )
  );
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

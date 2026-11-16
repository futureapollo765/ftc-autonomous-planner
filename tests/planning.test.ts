import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { mkdtemp, readFile, rm, writeFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import test from 'node:test';
import { fileURLToPath } from 'node:url';
import { generateRoute } from '../packages/export-roadrunner/index.ts';
import {
  matchingResult, poseAt, resolveProject, type CompilationRequest,
} from '../packages/planning/index.ts';
import { compileMotion } from '../packages/planning/worker.ts';
import { configurationHash, exampleProject, projectHash } from '../packages/project/index.ts';

const workerPath = fileURLToPath(new URL('../jvm/roadrunner-worker/worker.mjs', import.meta.url));
const proofPath = new URL('../jvm/roadrunner-worker/proof-request.json', import.meta.url);

function near(actual: number, expected: number, label: string) {
  assert.ok(Math.abs(actual - expected) < 1e-8, `${label}: expected ${expected}, got ${actual}`);
}

test('resolving a route preserves the independent body heading, line tangent and full turns', () => {
  const project = exampleProject();
  project.routine = {
    start: { x: 0, y: 0, heading: 2.9 },
    steps: [
      { type: 'line', x: -12, y: 12 },
      { type: 'turn', angle: 3 * Math.PI },
      { type: 'line', x: -24, y: 12 },
      { type: 'wait', seconds: 0.25 },
    ],
  };

  const request = resolveProject(project);
  assert.equal(request.projectRevision, projectHash(project));
  assert.equal(request.configurationRevision, configurationHash(project));
  assert.deepEqual(request.motion.units, { distance: 'inches', angle: 'radians', time: 'seconds' });
  assert.deepEqual(request.motion.start, project.routine.start);
  assert.deepEqual(request.motion.operations, [
    { type: 'line', x: -12, y: 12, tangent: 3 * Math.PI / 4, stepIndex: 0 },
    { type: 'turn', angle: 3 * Math.PI },
    { type: 'line', x: -24, y: 12, tangent: Math.PI, stepIndex: 2 },
    { type: 'wait', seconds: 0.25 },
  ]);
  assert.equal(request.motion.constraints.effectiveTrackWidth, project.calibration.effectiveTrackWidth);
  assert.equal(request.motion.constraints.lateralMultiplier,
    project.calibration.inPerTick! / project.calibration.lateralInPerTick!);
});

test('both revisions must match the current compile request', () => {
  const project = exampleProject();
  const original = resolveProject(project);
  const completed = {
    projectRevision: original.projectRevision,
    configurationRevision: original.configurationRevision,
    duration: 1,
    samples: [],
  };

  assert.equal(matchingResult(original, completed), true);
  const routeEdit = structuredClone(project);
  routeEdit.routine.steps.push({ type: 'wait', seconds: 1 });
  const newRoute = resolveProject(routeEdit);
  assert.equal(newRoute.configurationRevision, original.configurationRevision);
  assert.equal(matchingResult(newRoute, completed), false);

  const configEdit = structuredClone(project);
  configEdit.limits.maxWheelVel += 5;
  const newConfiguration = resolveProject(configEdit);
  assert.notEqual(newConfiguration.configurationRevision, original.configurationRevision);
  assert.equal(matchingResult(newConfiguration, { ...completed, projectRevision: newConfiguration.projectRevision }), false);
});

test('Road Runner compiles, samples and matches generated Java through a line, spline, turns and waits',
  { timeout: 120_000 }, async () => {
    const proof = JSON.parse(await readFile(proofPath, 'utf8')) as CompilationRequest;
    const project = exampleProject();
    project.routine = {
      start: proof.motion.start,
      steps: proof.motion.operations.map(operation => {
        if (operation.type === 'line') return { type: operation.type, x: operation.x, y: operation.y };
        return operation;
      }),
    };
    const { effectiveTrackWidth, lateralMultiplier, ...limits } = proof.motion.constraints;
    project.limits = limits;
    project.calibration.effectiveTrackWidth = effectiveTrackWidth;
    project.calibration.lateralInPerTick = project.calibration.inPerTick! / lateralMultiplier;
    const request = resolveProject(project);

    const result = await compileMotion(request);
    assert.ok(matchingResult(request, result));
    assert.deepEqual(result.phases.map(phase => phase.type), ['trajectory', 'turn', 'wait', 'turn', 'wait']);

    const firstWait = result.phases[2];
    near(firstWait.endTime - firstWait.startTime, 0.75, 'first wait duration');
    const hold = poseAt(result.samples, (firstWait.startTime + firstWait.endTime) / 2)!;
    near(hold.x, 26, 'position held during wait, x');
    near(hold.y, 21, 'position held during wait, y');
    near(hold.heading, 3 + 7.2, 'unwrapped positive turn');
    near(result.duration - result.phases[4].startTime, 0.25, 'final wait duration');
    near(result.samples.at(-1)!.heading, 3 + 7.2 - 8.3, 'unwrapped negative turn');
    near(result.samples.at(-1)!.time, result.duration, 'last timestamp');
    assert.ok(result.samples.some(sample => sample.x > 0 && sample.x < 26 && sample.y > 5 && sample.y < 21));
    assert.ok(result.samples.every((sample, i, samples) => i === 0 || sample.time > samples[i - 1].time));

    const directory = await mkdtemp(join(tmpdir(), 'ftcplan-parity-'));
    try {
      const route = join(directory, 'PlannedRoute.java');
      await writeFile(route, generateRoute(request.motion));
      const parity = JSON.parse(execFileSync(process.execPath, [workerPath, 'verify', route], {
        input: JSON.stringify(request),
        encoding: 'utf8',
        timeout: 90_000,
      }));
      assert.equal(parity.samples, result.samples.length);
      assert.equal(parity.phases, result.phases.length);
      near(parity.duration, result.duration, 'generated route duration');
      near(parity.maximumTimeError, 0, 'sample time parity');
      near(parity.maximumPositionError, 0, 'sample position parity');
      near(parity.maximumHeadingError, 0, 'sample heading parity');
    } finally {
      await rm(directory, { recursive: true, force: true });
    }
  });

test('finite long waits retain finite, strictly increasing timestamps', async () => {
  const project = exampleProject();
  project.routine.steps = [
    { type: 'wait', seconds: 1e308 },
    { type: 'wait', seconds: 1 },
  ];
  const preview = await compileMotion(resolveProject(project));
  assert.equal(preview.duration, 1e308);
  assert.equal(preview.samples.at(-1)!.time, preview.duration);
  assert.ok(preview.samples.every((sample, i, all) => Number.isFinite(sample.time)
    && (i === 0 || sample.time > all[i - 1].time)));
});

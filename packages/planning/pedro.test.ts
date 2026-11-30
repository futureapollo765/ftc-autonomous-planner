import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { mkdtemp, rm, writeFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import test from 'node:test';
import { fileURLToPath } from 'node:url';
import { generatePedroRoute } from '../export-pedro/index.ts';
import { validateProject, configurationHash, projectHash, withPedroAssumptions, exampleProject } from '../project/index.ts';
import { poseAt } from './index.ts';
import { resolvedGeometryWarnings, resolvePedroProject } from './pedro.ts';
import { exportPedroBundle } from '../export-pedro/index.ts';
import { compileMotion } from './worker.ts';

function near(actual: number, expected: number, label: string) {
  assert.ok(Math.abs(actual - expected) < 1e-8, `${label}: expected ${expected}, got ${actual}`);
}

test('Pedro resolves explicit controls, shortest linear heading, and complete relative turns', () => {
  const project = withPedroAssumptions(exampleProject());
  project.routine = {
    start: { x: 0, y: 0, heading: 3 },
    steps: [
      { type: 'bezier', x: 24, y: 24, control1: {x: 12, y: 0}, control2: {x: 24, y: 12}, headingMode: 'linear', endHeading: -3 },
      { type: 'turn', angle: 3 * Math.PI },
      { type: 'line', x: 30, y: 24 },
    ],
  };
  const request = resolvePedroProject(project);
  assert.equal(request.backend, 'pedro-3.0');
  assert.equal(request.projectRevision, projectHash(project));
  assert.equal(request.configurationRevision, configurationHash(project));
  assert.deepEqual(request.motion.units, {distance: 'inches', angle: 'radians', time: 'seconds'});
  const [curve, turn, line] = request.motion.operations;
  assert.equal(curve.type, 'bezier');
  assert.equal(line.type, 'line');
  if (curve.type !== 'bezier' || line.type !== 'line') throw new Error('Unexpected move types');
  assert.deepEqual(curve.controls, [{x: 12, y: 0}, {x: 24, y: 12}]);
  near(curve.end.heading, 2 * Math.PI - 3, 'shortest absolute heading');
  assert.deepEqual(turn, {type: 'turn', angle: 3 * Math.PI});
  near(line.start.heading, 5 * Math.PI - 3, 'line after full turn');
  near(line.end.heading, line.start.heading, 'line holds heading');
  assert.deepEqual(resolvedGeometryWarnings(request.motion), []);
});

test('Pedro tangent headings determine the starting heading of later moves', async () => {
  const project = withPedroAssumptions(exampleProject());
  project.routine = {
    start: {x: 0, y: 0, heading: 0},
    steps: [
      {type: 'bezier', x: 24, y: 24, control1: {x: 12, y: 0}, control2: {x: 24, y: 12}, headingMode: 'tangent'},
      {type: 'turn', angle: 3 * Math.PI},
      {type: 'wait', seconds: 0.5},
      {type: 'line', x: 24, y: 36},
    ],
  };
  const request = resolvePedroProject(project);
  const last = request.motion.operations.at(-1)!;
  assert.equal(last.type, 'line');
  if (last.type !== 'line') throw new Error('Expected a line');
  near(last.start.heading, 3.5 * Math.PI, 'resolved unwrapped tangent plus turn');
  const result = await compileMotion(request);
  assert.equal(result.backend, 'pedro-3.0.2');
  assert.equal(result.timing, 'estimated');
  near(result.samples.at(-1)!.heading, 3.5 * Math.PI, 'sampled unwrapped tangent plus turn');
  const hold = result.phases[2];
  const middle = poseAt(result.samples, (hold.startTime + hold.endTime) / 2)!;
  near(middle.x, 24, 'wait x'); near(middle.y, 24, 'wait y');
  near(middle.heading, 3.5 * Math.PI, 'wait heading');
  assert.deepEqual(result.phases.map(phase => phase.type), ['trajectory', 'turn', 'wait', 'trajectory']);
});

test('legacy spline conversion places cubic controls along saved endpoint tangents', () => {
  const project = withPedroAssumptions(exampleProject());
  project.routine = {
    start: {x: 0, y: 0, heading: 1},
    steps: [{type: 'spline', x: 30, y: 0, startTangent: Math.PI / 2, endTangent: 0}],
  };
  const [move] = resolvePedroProject(project).motion.operations;
  assert.equal(move.type, 'bezier');
  if (move.type !== 'bezier') throw new Error('Expected cubic conversion');
  near(move.controls[0].x, 0, 'first handle x'); near(move.controls[0].y, 10, 'first handle y');
  near(move.controls[1].x, 20, 'second handle x'); near(move.controls[1].y, 0, 'second handle y');
  assert.equal(move.headingMode, 'constant');
  assert.equal(move.end.heading, 1);
});

test('Pedro preview uses dense real geometry and reports upstream S-curve length uncertainty', async () => {
  const project = withPedroAssumptions(exampleProject());
  project.routine = {
    start: {x: 0, y: 0, heading: 0},
    steps: [{type: 'bezier', x: 30, y: 0, control1: {x: 0, y: 30}, control2: {x: 30, y: -30}, headingMode: 'constant'}],
  };
  const result = await compileMotion(resolvePedroProject(project));
  assert.ok(result.pathLength! > 45);
  assert.ok(result.samples.some(sample => sample.y > 8));
  assert.ok(result.samples.some(sample => sample.y < -8));
  assert.ok(result.warnings?.some(warning => warning.includes('arc-length estimate')));
  near(result.samples.at(-1)!.x, 30, 'S-curve final x');
  near(result.samples.at(-1)!.y, 0, 'S-curve final y');
});

test('legacy spline conversion rejects cusps before preview and export', async () => {
  const project = withPedroAssumptions(exampleProject());
  project.routine = {start:{x:0,y:0,heading:0}, steps:[{type:'spline',x:30,y:0,startTangent:Math.PI,endTangent:Math.PI}]};
  assert.throws(() => resolvePedroProject(project), /stationary point or cusp/);
  await assert.rejects(exportPedroBundle(project), /stationary point or cusp/);
});

test('Pedro warns when a connected tangent path changes the body heading abruptly', async () => {
  const project = withPedroAssumptions(exampleProject());
  project.routine = {
    start: {x: 0, y: 0, heading: 0},
    steps: [
      {type: 'line', x: 12, y: 0},
      {type: 'bezier', x: 24, y: 12, control1: {x: 12, y: 6}, control2: {x: 24, y: 6}, headingMode: 'tangent'},
    ],
  };
  const result = await compileMotion(resolvePedroProject(project));
  assert.ok(result.warnings?.some(warning => warning.includes('Neighboring paths have a heading discontinuity')));
  assert.ok(resolvedGeometryWarnings(resolvePedroProject(project).motion).some(warning => warning.includes('Neighboring paths have a heading discontinuity')));
});

test('a stationary closed cubic is rejected before preview and export while a regular loop remains valid', async () => {
  const project = withPedroAssumptions(exampleProject());
  project.routine = {
    start: {x: 0, y: 0, heading: 0},
    steps: [{type: 'bezier', x: 0, y: 0, control1: {x: 12, y: 0}, control2: {x: -12, y: 0}, headingMode: 'constant'}],
  };
  assert.throws(() => resolvePedroProject(project), /stationary point or cusp/);
  await assert.rejects(exportPedroBundle(project), /stationary point or cusp/);
  const step = project.routine.steps[0];
  if (step.type !== 'bezier') throw new Error('Expected cubic');
  step.control1.y = 12; step.control2.y = 12;
  const result = await compileMotion(resolvePedroProject(project));
  assert.ok(result.pathLength! > 20);
  assert.ok(Object.keys(await exportPedroBundle(project)).length > 0);
});

test('real Pedro line and Bezier geometry matches generated Java through full turns and waits', {timeout: 120_000}, async () => {
  const project = withPedroAssumptions(exampleProject());
  project.routine = {
    start: {x: -48, y: -24, heading: 0},
    steps: [
      {type: 'line', x: -24, y: -24},
      {type: 'bezier', x: 24, y: 24, control1: {x: 0, y: -24}, control2: {x: 24, y: 0}, headingMode: 'linear', endHeading: Math.PI / 2},
      {type: 'turn', angle: 7.2},
      {type: 'wait', seconds: 0.75},
      {type: 'turn', angle: -8.3},
    ],
  };
  const request = resolvePedroProject(project);
  const result = await compileMotion(request);
  assert.deepEqual(result.phases.map(phase => phase.type), ['trajectory', 'turn', 'wait', 'turn']);
  assert.equal(result.timing, 'estimated');
  assert.ok(result.pathLength! > 98 && result.pathLength! < 99);
  near(result.samples.at(-1)!.heading, Math.PI / 2 + 7.2 - 8.3, 'full positive and negative turns');
  const directory = await mkdtemp(join(tmpdir(), 'ftcplan-pedro-parity-'));
  try {
    const route = join(directory, 'PlannedPedroRoute.java');
    await writeFile(route, generatePedroRoute(request.motion));
    const worker = fileURLToPath(new URL('../../jvm/pedro-worker/worker.mjs', import.meta.url));
    const parity = JSON.parse(execFileSync(process.execPath, [worker, 'verify', route], {
      input: JSON.stringify(request), encoding: 'utf8', timeout: 90_000,
    }));
    assert.equal(parity.backend, 'pedro-3.0.2');
    assert.equal(parity.samples, result.samples.length);
    assert.equal(parity.phases, result.phases.length);
    near(parity.duration, result.duration, 'estimated playback duration parity');
    near(parity.maximumTimeError, 0, 'sample time parity');
    near(parity.maximumPositionError, 0, 'sample position parity');
    near(parity.maximumHeadingError, 0, 'sample heading parity');
  } finally {
    await rm(directory, {recursive: true, force: true});
  }
});

test('connected Pedro moves apply native speed modifiers, restore the default and retain endpoint holds', {timeout: 120_000}, async () => {
  const project = withPedroAssumptions(exampleProject());
  project.limits.maxWheelVel = 24;
  project.routine = {start: {x:0,y:0,heading:0}, steps:[
    {type:'line', x:12, y:0, timing:{mode:'speed',speed:4}},
    {type:'bezier', x:24, y:12, control1:{x:20,y:0}, control2:{x:24,y:5}, headingMode:'constant',
      timing:{mode:'duration',seconds:5}},
    {type:'line', x:48, y:12},
    {type:'wait', seconds:1.25},
  ]};
  const request = resolvePedroProject(project);
  const preview = await compileMotion(request);
  assert.deepEqual(preview.phases.map(phase => phase.type), ['trajectory', 'wait']);
  near(preview.phases[0].endTime, 3 + 5 + 1, 'segment travel estimates');
  near(preview.duration, 10.25, 'including explicit endpoint dwell');
  const temp = await mkdtemp(join(tmpdir(), 'pedro-move-speeds-'));
  try {
    const path = join(temp, 'PlannedPedroRoute.java');
    const worker = fileURLToPath(new URL('../../jvm/pedro-worker/worker.mjs', import.meta.url));
    const verify = () => execFileSync(process.execPath, [worker, 'verify', path], {
      input: JSON.stringify(request), encoding:'utf8', stdio:['pipe','pipe','pipe'],
    });
    const source = generatePedroRoute(request.motion);
    await writeFile(path, source);
    assert.equal(JSON.parse(verify()).maximumTimeError, 0);
    await writeFile(path, source.replace('velocityLimit, 4.0)', 'velocityLimit, 8.0)'));
    assert.throws(verify, /differs/);
  } finally { await rm(temp, {recursive:true, force:true}); }
});

test('move timing validates duration and reports unreachable speed and watchdog time', () => {
  const project = withPedroAssumptions(exampleProject());
  project.limits.maxWheelVel = 10;
  project.routine = {start:{x:0,y:0,heading:0},steps:[
    {type:'line',x:30,y:0,timing:{mode:'duration',seconds:.5}},
    {type:'line',x:60,y:0,timing:{mode:'speed',speed:1}},
  ]};
  const issues = validateProject(project, 'export');
  assert.ok(issues.some(issue => issue.severity === 'warning' && issue.message.includes('global speed limit')));
  assert.ok(issues.some(issue => issue.severity === 'warning' && issue.message.includes('motion block timeout')));
  const first = resolvePedroProject(project).motion.operations[0];
  assert.equal(first.type === 'line' && first.speedLimit, 10);
  project.routine.steps[0] = {type:'line', x:30,y:0,timing:{mode:'duration',seconds:0}};
  assert.throws(() => resolvePedroProject(project), /timing.seconds/);
});

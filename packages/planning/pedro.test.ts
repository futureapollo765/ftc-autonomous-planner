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
import { createDevice } from '../project/devices.ts';
import { smoothBezierJoin } from '../geometry/curves.ts';
import { compileBrowserMotion } from './browser.ts';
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

test('a reversal brakes to a shared zero-speed endpoint, keeps boundary markers in order and exports two paths', {timeout: 120_000}, async () => {
  const project = withPedroAssumptions(exampleProject());
  const device = createDevice(project, 'intake');
  Object.assign(device, {enabled: true, hardwareName: 'testRoller'});
  project.robot.devices = [device];
  const stop = {id: 'on-arrival', deviceId: device.id, command: 'stop' as const, progress: 1};
  const start = {id: 'on-departure', deviceId: device.id, command: 'power' as const, value: 0.5, progress: 0};
  project.routine = {start: {x:0, y:-20, heading:-89 * Math.PI / 180}, steps: [
    {type:'line', x:0, y:-12},
    {type:'bezier', x:7, y:16, control1:{x:0,y:-6}, control2:{x:7,y:11}, headingMode:'constant', markers:[stop]},
    {type:'bezier', x:13,y:-8, control1:{x:7,y:10}, control2:{x:13,y:-3}, headingMode:'constant', markers:[start]},
    {type:'bezier', x:25,y:-16, control1:{x:13,y:-13}, control2:{x:20,y:-16}, headingMode:'tangent'},
  ]};
  const request = resolvePedroProject(project);
  const moves = request.motion.operations;
  assert.deepEqual(moves.map(move => 'stopAtEnd' in move), [false, true, false, false]);
  const issues = validateProject(project);
  assert.ok(issues.some(issue => issue.path === 'routine.steps.2' && /Steps 2 → 3.*180°.*heading changes 0°.*brakes and settles/.test(issue.message)));
  assert.ok(issues.some(issue => issue.path === 'routine.steps.3' && /Steps 3 → 4.*Travel changes 0°.*heading changes -1°/.test(issue.message)));
  for (const result of [compileBrowserMotion(project), await compileMotion(request)]) {
    assert.deepEqual(result.phases.map(phase => [phase.type, phase.stopAtEnd]), [['trajectory','reversal'],['trajectory',undefined]]);
    const sampleIndex = result.samples.findIndex(sample => sample.targetSpeed === 0);
    const cusp = result.samples[sampleIndex], incoming = result.samples[sampleIndex-1], outgoing = result.samples[sampleIndex+1];
    near(cusp.x, 7, 'cusp x'); near(cusp.y, 16, 'cusp y');
    near(cusp.time, result.phases[0].endTime, 'cusp arrival');
    near(cusp.time, result.phases[1].startTime, 'cusp departure without a fixed dwell');
    const intoStop = Math.hypot(cusp.x - incoming.x, cusp.y - incoming.y);
    const fromStop = Math.hypot(outgoing.x - cusp.x, outgoing.y - cusp.y);
    near(cusp.time - incoming.time, Math.sqrt(2 * intoStop / -project.limits.minProfileAccel), 'deceleration to rest');
    near(outgoing.time - cusp.time, Math.sqrt(2 * fromStop / project.limits.maxProfileAccel), 'acceleration from rest');
    assert.deepEqual(result.deviceEvents?.map(event => event.markerId), ['on-arrival', 'on-departure']);
    result.deviceEvents!.forEach(event => near(event.time,cusp.time,'boundary marker time'));
    assert.ok(result.samples.every((sample, i) => !i || sample.time > result.samples[i-1].time));
  }
  const dir = await mkdtemp(join(tmpdir(), 'ftc-reversal-'));
  try {
    const route = join(dir, 'PlannedPedroRoute.java');
    const source = generatePedroRoute(request.motion);
    assert.ok(source.includes('new int[][]{new int[]{0, 1}, new int[]{2, 3}}'));
    await writeFile(route, source);
    const worker = fileURLToPath(new URL('../../jvm/pedro-worker/worker.mjs', import.meta.url));
    const verify = () => execFileSync(process.execPath, [worker,'verify',route], {input:JSON.stringify(request), encoding:'utf8', stdio:'pipe'});
    assert.equal(JSON.parse(verify()).maximumTimeError, 0);
    await writeFile(route, source.replace('new boolean[]{true, false}', 'new boolean[]{false, false}'));
    assert.throws(verify, /differs/);
  } finally { await rm(dir, {recursive:true, force:true}); }

  smoothBezierJoin(project, 2);
  assert.ok(resolvePedroProject(project).motion.operations.every(move => !('stopAtEnd' in move)));
  assert.equal(compileBrowserMotion(project).phases.length, 1);
});

test('consecutive reversals can enclose a short line that both starts and ends at rest', async () => {
  const project = withPedroAssumptions(exampleProject());
  project.limits.maxProfileAccel = 4; project.limits.minProfileAccel = -4;
  project.routine = {start:{x:0,y:0,heading:0},steps:[
    {type:'line',x:6,y:0}, {type:'line',x:5,y:0}, {type:'line',x:10,y:0},
  ]};
  for (const result of [compileBrowserMotion(project), await compileMotion(resolvePedroProject(project))]) {
    assert.equal(result.samples.filter(sample => sample.targetSpeed === 0).length, 2);
    near(result.phases[1].endTime - result.phases[1].startTime, 1, 'one inch between stops with a triangular speed profile');
  }
});

test('a short dwell and standalone device action retain reversal gating, marker order and departure from rest', async () => {
  const project = withPedroAssumptions(exampleProject());
  const device = createDevice(project, 'intake');
  Object.assign(device, {enabled: true, hardwareName: 'testRoller'});
  project.robot.devices = [device];
  project.routine = {start:{x:0,y:0,heading:0},steps:[
    {type:'line',x:12,y:0,markers:[{id:'arrive', deviceId:device.id, command:'stop', progress:1}]},
    {type:'wait',seconds:.01},
    {type:'device',deviceId:device.id, command:'power',value:.5},
    {type:'line',x:3,y:0,markers:[{id:'depart',deviceId:device.id,command:'stop',progress:0}]},
  ]};
  const plan = resolvePedroProject(project);
  assert.ok(validateProject(project).some(issue => issue.path === 'routine.steps.3' && issue.message.includes('Steps 1 → 4')));
  assert.match(generatePedroRoute(plan.motion), /reversalStops\(\) \{ return new boolean\[\]\{true, false\}/);
  for (const preview of [compileBrowserMotion(project), await compileMotion(plan)]) {
    assert.deepEqual(preview.phases.map(phase => phase.type), ['trajectory','wait','device','trajectory']);
    const [arrival, wait,, departure] = preview.phases;
    assert.equal(arrival.stopAtEnd, 'reversal');
    near(wait.endTime - wait.startTime,.01,'explicit dwell time');
    near(departure.startTime, arrival.endTime+.01,'departure after dwell');
    assert.deepEqual(preview.deviceEvents!.map(event => event.markerId ?? 'standalone'), ['arrive','standalone','depart']);
    near(preview.deviceEvents![0].time, arrival.endTime,'arrival marker time');
    near(preview.deviceEvents![1].time, departure.startTime,'standalone action time');
    near(preview.deviceEvents![2].time, departure.startTime,'return marker time');
    const endOfWait = preview.samples.findIndex(sample => sample.time === wait.endTime);
    assert.equal(preview.samples[endOfWait].targetSpeed, 0);
    const leaving = preview.samples[endOfWait + 1];
    near(leaving.time - departure.startTime, Math.sqrt(2*(12-leaving.x)/project.limits.maxProfileAccel), 'measured motion restarts from zero');
  }
  project.routine.steps[1] = {type:'wait',seconds:0};
  assert.ok(validateProject(project).some(issue => issue.path === 'routine.steps.1.seconds' && issue.severity === 'error'));
  project.routine.steps.splice(1,1); // The editor removes a zero dwell, leaving a zero-time mechanism command.
  assert.ok('stopAtEnd' in resolvePedroProject(project).motion.operations[0]);
  project.routine.steps.splice(1,0,{type:'turn',angle:Math.PI/2});
  assert.ok(!('stopAtEnd' in resolvePedroProject(project).motion.operations[0]));
});

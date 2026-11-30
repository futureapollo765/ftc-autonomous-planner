import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { mkdtemp, rm, writeFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { fileURLToPath } from 'node:url';
import test from 'node:test';
import { generateRoute } from '../export-roadrunner/index.ts';
import { createDevice } from '../project/devices.ts';
import { exampleProject, type PathMarker } from '../project/index.ts';
import { poseAt, resolveProject } from './index.ts';
import { compileMotion } from './worker.ts';

function projectWithIntake() {
  const project = exampleProject();
  const intake = createDevice(project, 'intake');
  intake.enabled = true;
  intake.hardwareName = 'path-intake';
  project.robot.devices = [intake];
  project.routine.start = {x: 0, y: 0, heading: 0};
  return project;
}
const marker = (id: string, progress: number, value = 0.5): PathMarker => ({
  id, progress, deviceId: 'device-1', command: 'power', value,
});
const worker = fileURLToPath(new URL('../../jvm/roadrunner-worker/worker.mjs', import.meta.url));

test('Road Runner displacement markers preserve continuous profiles and local move distances', async () => {
  const project = projectWithIntake();
  project.routine.steps = [{type:'line',x:12,y:0}, {type:'line',x:48,y:0}];
  const baseline = await compileMotion(resolveProject(project));
  project.routine.steps = [
    {type:'line',x:12,y:0,markers:[marker('first-end',1),marker('first-start',0),marker('first-middle',0.5)]},
    {type:'line',x:48,y:0,markers:[marker('second-start',0),marker('quarter',0.25),marker('same-a',0.5,0.2),marker('same-b',0.5,0.7),marker('last',1)]},
  ];
  const preview = await compileMotion(resolveProject(project));
  assert.deepEqual(preview.samples, baseline.samples);
  assert.deepEqual(preview.phases, baseline.phases);
  assert.equal(preview.duration, baseline.duration);
  assert.equal(preview.phases.length, 1);
  assert.deepEqual(preview.deviceEvents!.map(event => event.markerId), ['first-start','first-middle','first-end','second-start','quarter','same-a','same-b','last']);
  for (const [index, x] of [0,6,12,12,21,30,30,48].entries()) {
    assert.ok(Math.abs(poseAt(preview.samples, preview.deviceEvents![index].time)!.x - x) < 0.01);
  }
  assert.equal(preview.deviceEvents![0].time, 0);
  assert.equal(preview.deviceEvents!.at(-1)!.time, preview.duration);
  assert.deepEqual(preview.motionPaths, baseline.motionPaths);
  assert.deepEqual(preview.motionPaths!.map(path => path.stepIndex), [0,1]);
});

test('Road Runner spline markers retain arc length, endpoint ordering, and generated Java parity', {timeout:120_000}, async () => {
  const project = projectWithIntake();
  project.routine.steps = [
    {type:'spline',x:30,y:24,startTangent:0,endTangent:Math.PI / 2,markers:[marker('curve-start',0),marker('curve-quarter',0.25),marker('curve-half',0.5),marker('curve-end',1)]},
    {type:'device',deviceId:'device-1',command:'stop'},
    {type:'wait',seconds:0.2},
    {type:'line',x:30,y:48,markers:[marker('next-start',0),marker('next-end',1)]},
    {type:'device',deviceId:'device-1',command:'stop'},
  ];
  const request = resolveProject(project);
  const preview = await compileMotion(request);
  assert.deepEqual(preview.deviceEvents!.map(event => event.markerId ?? 'stop'), ['curve-start','curve-quarter','curve-half','curve-end','stop','next-start','next-end','stop']);
  assert.equal(preview.deviceEvents![3].time, preview.deviceEvents![4].time);
  assert.equal(preview.deviceEvents![6].time, preview.deviceEvents![7].time);
  assert.deepEqual(preview.motionPaths!.map(path => path.stepIndex), [0,3]);
  const path = preview.motionPaths![0].samples;
  for (const [index, progress] of [0,0.25,0.5,1].entries()) {
    const after = path.findIndex(point => point.progress >= progress);
    const b = path[after], a = path[Math.max(0, after - 1)];
    const f = a === b ? 0 : (progress - a.progress) / (b.progress - a.progress);
    const pose = poseAt(preview.samples, preview.deviceEvents![index].time)!;
    assert.ok(Math.hypot(pose.x - (a.x + (b.x-a.x)*f), pose.y - (a.y + (b.y-a.y)*f)) < 0.02);
  }
  const directory = await mkdtemp(join(tmpdir(), 'rr-markers-'));
  try {
    const file = join(directory, 'PlannedRoute.java');
    const source = generateRoute(request.motion);
    await writeFile(file, source);
    const verify = () => JSON.parse(execFileSync(process.execPath, [worker,'verify',file], {input:JSON.stringify(request),encoding:'utf8',timeout:90_000,stdio:'pipe'}));
    const parity = verify();
    assert.equal(parity.deviceEvents, 8);
    assert.equal(parity.maximumTimeError, 0);
    assert.equal(parity.maximumPositionError, 0);
    assert.equal(parity.maximumHeadingError, 0);
    await writeFile(file, source.replace('length0 * 0.25', 'length0 * 0.35'));
    assert.throws(verify, /device action time/);
    await writeFile(file, source.replace('"curve-quarter"', '"wrong-marker"'));
    assert.throws(verify, /device action payload/);
    await writeFile(file, source.replace('"power", 0.5', '"power", 0.8'));
    assert.throws(verify, /device action payload/);
  } finally {
    await rm(directory, {recursive:true,force:true});
  }
});

test('Road Runner joined splines keep the same profiles and per-move arc geometry', {timeout:120_000}, async () => {
  const project = projectWithIntake();
  project.routine.steps = [
    {type:'spline',x:24,y:18,startTangent:0,endTangent:0},
    {type:'spline',x:48,y:0,startTangent:0,endTangent:0},
  ];
  const baseline = await compileMotion(resolveProject(project));
  const first = project.routine.steps[0], second = project.routine.steps[1];
  assert.equal(first.type, 'spline'); assert.equal(second.type, 'spline');
  if (first.type !== 'spline' || second.type !== 'spline') throw new Error('Expected spline moves');
  first.markers = [marker('join-before',1)];
  second.markers = [marker('join-after',0),marker('joined-mid',0.5)];
  const request = resolveProject(project);
  const preview = await compileMotion(request);
  assert.deepEqual(preview.samples, baseline.samples);
  assert.deepEqual(preview.phases, baseline.phases);
  assert.deepEqual(preview.motionPaths, baseline.motionPaths);
  assert.equal(preview.phases.length,1);
  assert.equal(preview.deviceEvents![0].time,preview.deviceEvents![1].time);
  const directory = await mkdtemp(join(tmpdir(), 'rr-joined-markers-'));
  try {
    const file = join(directory,'PlannedRoute.java');
    await writeFile(file,generateRoute(request.motion));
    const parity = JSON.parse(execFileSync(process.execPath,[worker,'verify',file],{input:JSON.stringify(request),encoding:'utf8',timeout:90_000,stdio:'pipe'}));
    assert.equal(parity.deviceEvents,3);
    assert.equal(parity.maximumPositionError,0);
  } finally { await rm(directory,{recursive:true,force:true}); }
});

test('Road Runner markers stay on their move across tangent breaks and reversals', {timeout:120_000}, async () => {
  const project = projectWithIntake();
  project.routine.steps = [{type:'line',x:12,y:0},{type:'line',x:12,y:12},{type:'line',x:12,y:0}];
  const baseline = await compileMotion(resolveProject(project));
  project.routine.steps.forEach((step,index) => { if(step.type==='line') step.markers=[marker(`start-${index}`,0),marker(`half-${index}`,0.5),marker(`end-${index}`,1)]; });
  const request = resolveProject(project);
  const preview = await compileMotion(request);
  assert.deepEqual(preview.samples,baseline.samples);
  assert.deepEqual(preview.phases,baseline.phases);
  assert.equal(preview.phases.length,3);
  for (let index=0;index<3;index++) {
    assert.equal(preview.deviceEvents![index*3].time,preview.phases[index].startTime);
    assert.equal(preview.deviceEvents![index*3+2].time,preview.phases[index].endTime);
  }
  const directory = await mkdtemp(join(tmpdir(),'rr-marker-breaks-'));
  try {
    const file=join(directory,'PlannedRoute.java'); await writeFile(file,generateRoute(request.motion));
    const parity=JSON.parse(execFileSync(process.execPath,[worker,'verify',file],{input:JSON.stringify(request),encoding:'utf8',timeout:90_000,stdio:'pipe'}));
    assert.equal(parity.deviceEvents,9); assert.equal(parity.maximumPositionError,0);
  } finally { await rm(directory,{recursive:true,force:true}); }
});

test('Road Runner applies independent speed and nominal duration limits on a continuous trajectory', {timeout:120_000}, async () => {
  const project = projectWithIntake();
  project.routine.steps = [
    { type: 'line', x: 32, y: 0, timing: {mode: 'speed', speed: 8}, markers: [marker('join', 1)] },
    { type: 'spline', x: 58, y: 18, startTangent: 0, endTangent: Math.PI / 2,
      timing: {mode: 'duration', seconds: 7}, markers: [marker('midpoint', .5), marker('arrived', 1)] },
    { type: 'wait', seconds: 1.25 },
    { type: 'line', x: 58, y: 42 },
  ];
  const request = resolveProject(project);
  const [first, curve, , inherited] = request.motion.operations;
  assert.ok(first.type === 'line' && curve.type === 'spline' && inherited.type === 'line');
  assert.equal(first.speedLimit, 8);
  assert.ok(curve.speedLimit! > Math.hypot(26, 18) / 7);
  assert.equal(inherited.speedLimit, undefined);
  const preview = await compileMotion(request);
  assert.deepEqual(preview.phases.map(phase => phase.type), ['trajectory', 'wait', 'trajectory']);
  const [junction, middle, end] = preview.deviceEvents!;
  assert.ok(junction.time >= 32 / 8 - .01);
  assert.ok(end.time - junction.time >= 7 - .02);
  assert.ok(junction.time < middle.time && middle.time < end.time);
  assert.ok(Math.abs(preview.phases[1].endTime - end.time - 1.25) < 1e-9);
  const directory = await mkdtemp(join(tmpdir(), 'rr-move-timing-'));
  try {
    const file = join(directory, 'PlannedRoute.java');
    const source = generateRoute(request.motion);
    await writeFile(file, source);
    const verify = () => JSON.parse(execFileSync(process.execPath, [worker, 'verify', file], {
      input: JSON.stringify(request), encoding: 'utf8', timeout: 90_000, stdio: 'pipe',
    }));
    assert.equal(verify().maximumTimeError, 0);
    await writeFile(file, source.replace('TranslationalVelConstraint(8.0)', 'TranslationalVelConstraint(16.0)'));
    assert.throws(verify);
  } finally { await rm(directory, {recursive: true, force: true}); }
});

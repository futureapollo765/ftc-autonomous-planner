import assert from 'node:assert/strict';
import test from 'node:test';
import { nearestPathPoint, pathMarkerPosition } from '../geometry/markers.ts';
import { createDevice } from '../project/devices.ts';
import { exampleProject, pedroExampleProject, type Project } from '../project/index.ts';
import { compileBrowserMotion } from './browser.ts';
import { poseAt, resolveProject } from './index.ts';
import { resolvePedroProject } from './pedro.ts';
import { compileMotion } from './worker.ts';

function withIntake(project: Project): Project {
  const intake = createDevice(project, 'intake');
  intake.enabled = true; intake.hardwareName = 'intake';
  project.robot.devices = [intake];
  return project;
}

function near(actual: number, expected: number, tolerance = 1e-8) {
  assert.ok(Math.abs(actual - expected) <= tolerance, `${actual} should be near ${expected} within ${tolerance}`);
}

test('web Pedro geometry agrees with real curve positions while clearly identifying estimated playback', async () => {
  const project = pedroExampleProject();
  project.routine = { start: { x: -30, y: -20, heading: 0 }, steps: [
    { type: 'bezier', x: 15, y: 20, control1: { x: -5, y: -25 }, control2: { x: -10, y: 30 }, headingMode: 'constant' },
    { type: 'spline', x: 40, y: 40, startTangent: .4, endTangent: .8 },
    { type: 'line', x: 50, y: 40 },
  ] };
  const web = compileBrowserMotion(project), actual = await compileMotion(resolvePedroProject(project));
  assert.equal(web.timing, 'estimated');
  assert.equal(web.backend, 'browser-pedro-3.0');
  assert.ok(web.warnings!.some(warning => warning.includes('does not run')));
  assert.deepEqual(web.phases.map(phase => phase.type), ['trajectory']);
  for (let stepIndex = 0; stepIndex < 3; stepIndex++) {
    for (const progress of [0, .13, .5, .72, 1]) {
      const a = pathMarkerPosition(web.motionPaths!, stepIndex, progress)!;
      const b = pathMarkerPosition(actual.motionPaths!, stepIndex, progress)!;
      near(a.x, b.x, 1e-7); near(a.y, b.y, 1e-7);
    }
  }
});

test('web Road Runner quintics match real curve shapes with bounded distance approximation and estimated timing', async () => {
  const project = exampleProject();
  project.routine = { start: { x: -40, y: -30, heading: 2.9 }, steps: [
    { type: 'line', x: -20, y: -30 },
    { type: 'spline', x: 15, y: 5, startTangent: 0, endTangent: Math.PI / 2 },
    { type: 'spline', x: 40, y: 35, startTangent: Math.PI / 2, endTangent: -.3 },
  ] };
  const web = compileBrowserMotion(project), actual = await compileMotion(resolveProject(project));
  assert.equal(web.backend, 'browser-roadrunner-1.0');
  assert.equal(web.timing, 'estimated');
  assert.ok(web.warnings!.some(warning => warning.includes('quintic')));
  assert.notEqual(web.duration, actual.duration, 'nominal playback must not masquerade as the real profile');
  for (let stepIndex = 0; stepIndex < 3; stepIndex++) {
    for (const progress of [0, .1, .3, .5, .7, .9, 1]) {
      const b = pathMarkerPosition(actual.motionPaths!, stepIndex, progress)!;
      const nearest = nearestPathPoint(web.motionPaths!.filter(path => path.stepIndex === stepIndex), b)!;
      assert.ok(nearest.distance < .003, 'sampled web curve should lie on the real quintic');
      near(nearest.progress, progress, .003);
    }
  }
  assert.ok(web.samples.every(sample => sample.heading === 2.9));
});

test('web path markers retain continuous motion, local arc fractions and boundary order for both targets', () => {
  for (const project of [withIntake(pedroExampleProject()), withIntake(exampleProject())]) {
    project.routine = { start: { x: 0, y: 0, heading: 0 }, steps: [
      { type: 'line', x: 30, y: 0, markers: [
        { id: 'end', progress: 1, deviceId: 'device-1', command: 'stop' },
        { id: 'start', progress: 0, deviceId: 'device-1', command: 'power', value: .2 },
        { id: 'middle-a', progress: .25, deviceId: 'device-1', command: 'power', value: .7 },
        { id: 'middle-b', progress: .25, deviceId: 'device-1', command: 'power', value: .5 },
      ] },
      { type: 'line', x: 60, y: 0, markers: [
        { id: 'next-start', progress: 0, deviceId: 'device-1', command: 'power', value: .4 },
        { id: 'final', progress: 1, deviceId: 'device-1', command: 'power', value: .1 },
      ] },
      { type: 'device', deviceId: 'device-1', command: 'stop' },
      { type: 'wait', seconds: .5 },
    ] };
    const marked = compileBrowserMotion(project), plain = structuredClone(project);
    for (const step of plain.routine.steps) if ('x' in step) delete step.markers;
    const baseline = compileBrowserMotion(plain);
    assert.deepEqual(marked.samples, baseline.samples);
    assert.deepEqual(marked.phases, baseline.phases);
    assert.deepEqual(marked.motionPaths, baseline.motionPaths);
    assert.equal(marked.duration, baseline.duration);
    assert.equal(marked.pathLength, baseline.pathLength);
    assert.deepEqual(marked.phases.map(phase => phase.type), ['trajectory', 'device', 'wait']);
    assert.deepEqual(marked.deviceEvents!.map(event => event.markerId ?? 'standalone'),
      ['start', 'middle-a', 'middle-b', 'end', 'next-start', 'final', 'standalone']);
    assert.deepEqual(marked.deviceEvents!.map(event => event.time), [0, .25, .25, 1, 1, 2, 2]);
    assert.ok(poseAt(marked.samples, .7)!.x > poseAt(marked.samples, .3)!.x);
  }
});

test('web headings preserve full signed turns, shortest linear interpolation and tangent winding', () => {
  const project = pedroExampleProject();
  project.routine = { start: { x: 0, y: 0, heading: 3 }, steps: [
    { type: 'bezier', x: 30, y: 0, control1: { x: 10, y: 0 }, control2: { x: 20, y: 0 }, headingMode: 'linear', endHeading: -3 },
    { type: 'turn', angle: 6 * Math.PI },
    { type: 'turn', angle: -4 * Math.PI },
    { type: 'wait', seconds: 1 },
  ] };
  const result = compileBrowserMotion(project);
  const linearEnd = 2 * Math.PI - 3;
  near(poseAt(result.samples, result.phases[0].endTime)!.heading, linearEnd);
  near(result.samples.at(-1)!.heading, linearEnd + 2 * Math.PI);
  assert.ok(result.samples.some(sample => sample.heading > linearEnd + 5 * Math.PI));
  assert.ok(result.samples.every((sample, i) => i === 0 || sample.time > result.samples[i - 1].time));
  project.routine = { start: { x: 0, y: 0, heading: Math.PI / 2 }, steps: [
    { type: 'bezier', x: 30, y: 30, control1: { x: 0, y: 20 }, control2: { x: 10, y: 30 }, headingMode: 'tangent' },
  ] };
  near(compileBrowserMotion(project).samples.at(-1)!.heading, 0);
});

test('web preview supports device-only routes and rejects invalid commands and unsupported curves', () => {
  const project = withIntake(pedroExampleProject());
  project.routine.steps = [
    { type: 'device', deviceId: 'device-1', command: 'power', value: .5 },
    { type: 'device', deviceId: 'device-1', command: 'stop' },
  ];
  const result = compileBrowserMotion(project);
  assert.equal(result.duration, 0);
  assert.equal(result.samples.length, 1);
  assert.deepEqual(result.deviceEvents!.map(event => event.command), ['power', 'stop']);
  project.robot.devices![0].enabled = false;
  assert.throws(() => compileBrowserMotion(project), /Enable and configure/);
  const legacy = pedroExampleProject(); legacy.exportTarget = 'roadrunner-1.0';
  assert.throws(() => compileBrowserMotion(legacy), /Bezier control points require the Pedro backend/);
});

test('web preview bounds oversized imports and rejects nonfinite or unrepresentable results', () => {
  const project = exampleProject();
  project.routine.steps = Array.from({ length: 1_001 }, () => ({ type: 'wait' as const, seconds: 1 }));
  assert.throws(() => compileBrowserMotion(project), /1000 route steps/);
  project.routine.steps = [{ type: 'wait', seconds: 1e308 }];
  assert.throws(() => compileBrowserMotion(project), /24 hours/);
  project.routine.steps = [{ type: 'turn', angle: 1e308 }];
  assert.throws(() => compileBrowserMotion(project), /Turn is too large/);
  project.routine.steps = [{ type: 'wait', seconds: 1 }, { type: 'wait', seconds: 1e-30 }];
  assert.throws(() => compileBrowserMotion(project), /increments are too small/);
  project.routine.steps = [{ type: 'line', x: Infinity, y: 0 }];
  assert.throws(() => compileBrowserMotion(project), /finite/);
});

test('web playback applies per-move limits to travel and marker times and keeps a distinct dwell', () => {
  for (const project of [withIntake(exampleProject()), withIntake(pedroExampleProject())]) {
    project.limits.maxWheelVel = 20;
    project.routine = {start: {x: 0, y: 0, heading: 0}, steps: [
      { type: 'line', x: 12, y: 0, timing: {mode: 'speed', speed: 4} },
      { type: 'line', x: 32, y: 0, timing: {mode: 'duration', seconds: 8},
        markers: [{id: 'collect', deviceId: project.robot.devices![0].id, command: 'power', value: .5, progress: .5}] },
      { type: 'wait', seconds: 2.5 },
      { type: 'line', x: 52, y: 0, timing: {mode: 'duration', seconds: .25} },
    ]};
    const preview = compileBrowserMotion(project);
    near(preview.deviceEvents![0].time, 7);
    near(preview.duration, 14.5);
    assert.deepEqual(preview.phases.map(({type, startTime, endTime}) => [type, startTime, endTime]), [
      ['trajectory', 0, 11], ['wait', 11, 13.5], ['trajectory', 13.5, 14.5],
    ]);
  }
});

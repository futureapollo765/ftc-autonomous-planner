import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { mkdtemp, rm, writeFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import test from 'node:test';
import { fileURLToPath } from 'node:url';
import { generateRoute } from '../export-roadrunner/index.ts';
import { generatePedroRoute } from '../export-pedro/index.ts';
import { createDevice } from '../project/devices.ts';
import { exampleProject, pedroExampleProject, type Project } from '../project/index.ts';
import { resolveProject, type CompilationResult, type DeviceOperation } from './index.ts';
import { resolvePedroProject } from './pedro.ts';
import { compileMotion } from './worker.ts';

function configuredProject(pedro: boolean): Project {
  const project = pedro ? pedroExampleProject() : exampleProject();
  project.robot.devices = [];
  for (const preset of ['intake', 'flywheel', 'servo', 'continuous-servo'] as const) {
    const device = createDevice(project, preset);
    device.enabled = true;
    device.hardwareName = `mechanism-${preset}`;
    if (device.kind === 'motor' && device.mode === 'velocity') {
      device.countsPerRevolution = 28;
      device.maxRpm = 6000;
    }
    project.robot.devices.push(device);
  }
  project.routine.start = {x:0, y:0, heading:0};
  return project;
}

const commands: DeviceOperation[] = [
  {type:'device', deviceId:'device-1', command:'power', value:0.6},
  {type:'device', deviceId:'device-2', command:'velocity', value:3600},
  {type:'device', deviceId:'device-3', command:'position', value:0.7},
  {type:'device', deviceId:'device-4', command:'power', value:-0.4},
  {type:'device', deviceId:'device-1', command:'stop'},
  {type:'device', deviceId:'device-2', command:'stop'},
];

function payloads(result: CompilationResult) {
  return result.deviceEvents?.map(({time: _time, ...command}) => ({type:'device', ...command}));
}

for (const pedro of [false, true]) {
  const backend = pedro ? 'Pedro' : 'Road Runner';
  test(`${backend} retains ordered device commands and verifies generated scheduling across movement and waits`, {timeout:120_000}, async () => {
    const project = configuredProject(pedro);
    project.routine.steps = [
      commands[0], commands[1],
      {type:'line', x:12, y:0},
      commands[2],
      {type:'wait', seconds:0.3},
      {type:'turn', angle:4 * Math.PI},
      {type:'line', x:12, y:12},
      ...commands.slice(3),
    ];
    const request = pedro ? resolvePedroProject(project) : resolveProject(project);
    const result = await compileMotion(request);
    assert.deepEqual(payloads(result), commands);
    assert.deepEqual(result.phases.map(phase => phase.type), ['device','device','trajectory','device','wait','turn','trajectory','device','device','device']);
    assert.deepEqual(result.deviceEvents!.slice(0,2).map(event => event.time), [0,0]);
    assert.equal(result.deviceEvents![2].time, result.phases[2].endTime);
    assert.deepEqual(result.deviceEvents!.slice(3).map(event => event.time), [result.duration, result.duration, result.duration]);
    assert.equal(result.samples.at(-1)!.x, 12);
    assert.equal(result.samples.at(-1)!.y, 12);
    assert.ok(Math.abs(result.samples.at(-1)!.heading - 4 * Math.PI) < 1e-8);
    assert.ok(result.samples.every((sample, index, all) => index === 0 || sample.time > all[index - 1].time));

    const directory = await mkdtemp(join(tmpdir(), 'ftc-device-parity-'));
    try {
      const route = join(directory, pedro ? 'PlannedPedroRoute.java' : 'PlannedRoute.java');
      const source = pedro ? generatePedroRoute(resolvePedroProject(project).motion) : generateRoute(resolveProject(project).motion);
      await writeFile(route, source);
      const worker = fileURLToPath(new URL(pedro ? '../../jvm/pedro-worker/worker.mjs' : '../../jvm/roadrunner-worker/worker.mjs', import.meta.url));
      const parity = JSON.parse(execFileSync(process.execPath, [worker, 'verify', route], {input:JSON.stringify(request), encoding:'utf8', timeout:90_000}));
      assert.equal(parity.deviceEvents, commands.length);
      assert.equal(parity.phases, result.phases.length);
      assert.equal(parity.maximumTimeError, 0);
      assert.equal(parity.maximumPositionError, 0);
      assert.equal(parity.maximumHeadingError, 0);
      // Matching geometry alone is insufficient: the verifier also rejects a changed target.
      await writeFile(route, source.replace('3600.0', '3500.0'));
      assert.throws(() => execFileSync(process.execPath, [worker, 'verify', route], {
        input:JSON.stringify(request), encoding:'utf8', timeout:90_000, stdio:'pipe',
      }), /device action/i);
    } finally {
      await rm(directory, {recursive:true, force:true});
    }
  });

  test(`${backend} supports device-only routes and preserves same-time action ordering`, async () => {
    const project = configuredProject(pedro);
    project.routine.steps = commands;
    const result = await compileMotion(pedro ? resolvePedroProject(project) : resolveProject(project));
    assert.equal(result.duration, 0);
    assert.deepEqual(result.samples, [{time:0, ...project.routine.start}]);
    assert.deepEqual(payloads(result), commands);
    assert.ok(result.phases.every(phase => phase.type === 'device' && phase.startTime === 0 && phase.endTime === 0));
    assert.ok(result.deviceEvents!.every(event => event.time === 0));
  });

  test(`${backend} device commands split otherwise connected moves`, async () => {
    const project = configuredProject(pedro);
    project.routine.steps = [{type:'line',x:12,y:0}, commands[0], {type:'line',x:24,y:0}];
    const result = await compileMotion(pedro ? resolvePedroProject(project) : resolveProject(project));
    assert.deepEqual(result.phases.map(phase => phase.type), ['trajectory','device','trajectory']);
    assert.equal(result.deviceEvents![0].time, result.phases[0].endTime);
    assert.equal(result.deviceEvents![0].time, result.phases[2].startTime);
    const boundary = result.samples.find(sample => sample.time === result.deviceEvents![0].time)!;
    assert.equal(boundary.x, 12); assert.equal(boundary.y, 0);
  });
}

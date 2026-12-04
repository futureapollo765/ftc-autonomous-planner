import assert from 'node:assert/strict';
import test from 'node:test';
import { createProgramFixtures } from '../../fixtures/pedro/project.ts';
import { createPedroSetupProfile, pedroRouteCompatibility, readPedroSetupManifest } from './profile.ts';
import { exportPedroProgram } from './core.ts';

test('an ordinary program uses the selected setup only for the capabilities it invokes', () => {
  const [straight, cycle] = createProgramFixtures();
  const profile = createPedroSetupProfile(cycle);
  assert.deepEqual(readPedroSetupManifest(JSON.stringify({backend:'pedro-3.0', pedroSetup:profile})), profile);
  profile.targets = [];
  profile.features = ['paths', 'speed limits'];
  assert.deepEqual(pedroRouteCompatibility(straight, profile), []);
  const problems = pedroRouteCompatibility(cycle, profile);
  assert.ok(problems.some(text => text.includes('Step 2 marker “collect” calls power on Motor (device-1)') && text.includes('PlannedDevices')));
  for (const feature of ['path markers', 'reversal stops', 'waits', 'device actions', 'turns']) {
    assert.ok(problems.some(text => text.includes('requires ' + feature)), feature);
  }
  assert.throws(() => exportPedroProgram(cycle, cycle.name, [], profile), /Step 5 calls stop/);
});

test('device and group errors name the binding that changed, including signed member output', () => {
  const [, project] = createProgramFixtures();
  const installed = createPedroSetupProfile(project);
  const motor = project.robot.devices![0];
  motor.direction = 1;
  const member = project.robot.actuatorGroups![0].members[1];
  assert.ok('scale' in member);
  member.scale = .25;
  project.routine.steps.push({type:'device', deviceId:'test-pair', command:'power', value:1});
  const issues = pedroRouteCompatibility(project, installed);
  assert.ok(issues.some(text => text.includes('marker “collect”') && text.includes('direction is reverse in the setup and forward in the project')));
  assert.ok(issues.some(text => text.includes('test-pair') && text.includes('member 2 output factor is -0.5 in the setup and 0.25 in the project')));
  assert.deepEqual(pedroRouteCompatibility(project, createPedroSetupProfile(project)), []);
});

test('a shared pod binding affects only routes using that motor or a group containing it', () => {
  const [, project] = createProgramFixtures();
  const motor = project.robot.devices![0];
  assert.ok(motor.kind === 'motor' && motor.mode === 'power');
  motor.hub = 'Expansion Hub';
  motor.port = 3;
  const earlierSetup = createPedroSetupProfile(project);
  const pod = project.robot.localization.pods[0];
  pod.name = motor.hardwareName;
  pod.encoderSource = {hub: 'Expansion Hub', channel: 3};
  project.routine.steps.push({type:'device', deviceId:'test-pair', command:'power', value:1});

  const updatedSetup = createPedroSetupProfile(project);
  assert.equal(updatedSetup.targets.find(target => target.id === motor.id)!.binding['shared pod encoder'], 'Expansion Hub channel 3');
  assert.deepEqual(pedroRouteCompatibility(project, updatedSetup), []);
  const issues = pedroRouteCompatibility(project, earlierSetup);
  assert.ok(issues.some(text => text.includes('marker “collect”') && text.includes('shared pod encoder')));
  assert.ok(issues.some(text => text.includes('test-pair') && text.includes('member 1 shared pod encoder')));

  project.routine.steps = [{type:'line', x:12, y:1}];
  assert.deepEqual(pedroRouteCompatibility(project, earlierSetup), []);
});

test('check command modes, installed output bounds and servo stop availability', () => {
  const [, project] = createProgramFixtures();
  const profile = createPedroSetupProfile(project);
  const motor = profile.targets.find(target => target.id === 'device-1')!;
  motor.max = .3;
  assert.match(pedroRouteCompatibility(project, profile).join('\n'), /marker “collect”.*value 0.4.*-1 to 0.3/);
  motor.command = 'position';
  motor.stop = false;
  const messages = pedroRouteCompatibility(project, profile).join('\n');
  assert.match(messages, /marker “collect” calls power.*supports position/);
  assert.match(messages, /Step 5 calls stop.*supports position/);
});

test('compare installed speed limits using the requested speed or nominal segment duration', () => {
  const [project] = createProgramFixtures();
  const profile = createPedroSetupProfile(project);
  profile.maxWheelVel = 10;
  assert.match(pedroRouteCompatibility(project, profile).join('\n'), /Step 1 requests 11 in\/s.*10 in\/s/);
  const step = project.routine.steps[0];
  assert.ok(step.type === 'line');
  step.timing = {mode:'duration', seconds:2};
  assert.deepEqual(pedroRouteCompatibility(project, profile), []);
  step.timing.seconds = 1;
  assert.match(pedroRouteCompatibility(project, profile).join('\n'), /Step 1 requests 20 in\/s/);
});

test('identify the exact shared files needed by an older TeamCode setup', () => {
  const [project] = createProgramFixtures();
  const legacy = readPedroSetupManifest('{"backend":"pedro-3.0"}');
  assert.match(pedroRouteCompatibility(project, legacy).join('\n'), /PedroRoutine.java.*PlannedPedroAuto\(PedroRoutine\).*PlannedPedroRoute.withSpeed/);
  assert.throws(() => readPedroSetupManifest('{"backend":"roadrunner-1.0"}'), /Pedro full robot setup/);
  assert.throws(() => readPedroSetupManifest('{"backend":"pedro-3.0","pedroSetup":{}}'), /incomplete capability information/);
});

import test from 'node:test';
import assert from 'node:assert/strict';
import { exampleProject, pedroExampleProject, parseProject, serializeProject, validateProject, withPedroAssumptions, pedroCalibrationStatus, calibrationBasis, pedroRuntimeSettings, configurationHash, pedroTranslationGain } from './index.ts';
import { createDevice } from './devices.ts';
import { moveRoutePoint, smoothBezierJoin } from '../geometry/curves.ts';

const errors = (project: ReturnType<typeof exampleProject>) => validateProject(project,'export').filter(issue=>issue.severity==='error');
test('Pedro defaults have distinct assumed tuning and legacy projects preserve their backend',()=>{
  const project=pedroExampleProject();
  assert.equal(project.exportTarget,'pedro-3.0');assert.equal(project.field.layout,'biobuzz-2026');
  assert.deepEqual(errors(project),[]);assert.deepEqual(parseProject(serializeProject(project)),project);
  assert.equal(parseProject(serializeProject(exampleProject())).exportTarget,'roadrunner-1.0');
  project.robot.geometry.length+=1;assert.equal(pedroCalibrationStatus(project),'stale');
  assert.ok(errors(project).some(issue=>issue.path==='pedroCalibration'));
});
test('Pedro tracking-wheel export accepts unknown unused Road Runner tuning',()=>{
  const project=withPedroAssumptions(exampleProject());
  project.robot.localization.type='tracking-wheels';
  for(const pod of project.robot.localization.pods)pod.countsPerRevolution=8192;
  for(const key of Object.keys(project.calibration))if(!['basis','provenance'].includes(key))(project.calibration as Record<string,unknown>)[key]=null;
  project.calibration.provenance='unknown';project.calibration.basis=null;
  project.pedroCalibration!.basis=calibrationBasis(project);
  assert.deepEqual(errors(project),[]);
  project.calibration.kV = -1;
  project.calibration.inPerTick = -1;
  assert.deepEqual(errors(project),[], 'Unused Road Runner values cannot block Pedro tracking-wheel export');
  project.pedroCalibration!.forwardQuadraticBrake=0;
  assert.deepEqual(errors(project),[]);
});
test('old single-gain projects preserve explicit assumptions and require review of missing measurements', () => {
  const original = pedroExampleProject();
  const legacy = JSON.parse(serializeProject(original));
  delete legacy.pedroCalibration.forwardSecondaryP;
  delete legacy.pedroCalibration.strafeSecondaryP;
  const assumed = parseProject(JSON.stringify(legacy));
  assert.equal(pedroCalibrationStatus(assumed), 'assumed');
  assert.equal(assumed.pedroCalibration!.forwardSecondaryP, assumed.pedroCalibration!.forwardP);
  assert.deepEqual(errors(assumed), []);
  legacy.pedroCalibration.provenance = 'measured';
  legacy.pedroCalibration.strafeSecondaryP = 0.375;
  const migrated = parseProject(JSON.stringify(legacy));
  assert.equal(pedroCalibrationStatus(migrated), 'unknown');
  assert.equal(migrated.pedroCalibration!.forwardSecondaryP, null);
  assert.equal(migrated.pedroCalibration!.strafeSecondaryP, 0.375);
  assert.ok(errors(migrated).some(issue => issue.path === 'pedroCalibration.forwardSecondaryP'));
  assert.deepEqual(parseProject(serializeProject(migrated)), migrated);
});

test('translation gain selection uses absolute inches and signed fits retain their precision', () => {
  const project = pedroExampleProject();
  const tuning = project.pedroCalibration!;
  Object.assign(tuning, { forwardP: 0.25, forwardSecondaryP: 0.125,
    strafeP: 0.75, strafeSecondaryP: 0.375, headingP: 8,
    strafeLinearBrake: -1 / 73, headingQuadraticBrake: -Math.PI / 1000, coastP: 0 });
  for (const sign of [-1, 1]) {
    for (const axis of ['forward', 'strafe'] as const) {
      assert.equal(pedroTranslationGain(tuning, axis, sign * 2.499999), tuning[`${axis}SecondaryP`]);
      assert.equal(pedroTranslationGain(tuning, axis, sign * 2.5), tuning[`${axis}P`]);
      assert.equal(pedroTranslationGain(tuning, axis, sign * 2.500001), tuning[`${axis}P`]);
    }
  }
  assert.deepEqual(errors(project), []);
  assert.deepEqual(parseProject(serializeProject(project)).pedroCalibration, tuning);
  tuning.strafeSecondaryP = 0;
  assert.ok(errors(project).some(issue => issue.path === 'pedroCalibration.strafeSecondaryP'));
});

test('autonomous policy is validated independently of calibration and mount confirmation', () => {
  const project = pedroExampleProject();
  const basis = calibrationBasis(project);
  const config = configurationHash(project);
  assert.equal(pedroRuntimeSettings(project).maxDrivePower, 1);
  assert.equal(pedroRuntimeSettings(project).maxPathSpeed, 1);
  assert.equal(pedroRuntimeSettings(project).useStartupPowerRamp, false);
  project.pedroRuntime = {maxPathSpeed: 1.1, maxDrivePower: 0.35, useStartupPowerRamp: true};
  assert.equal(pedroRuntimeSettings(project).maxDrivePower, 0.35);
  assert.equal(pedroRuntimeSettings(project).useStartupPowerRamp, true);
  assert.ok(errors(project).some(issue => issue.path === 'pedroRuntime.maxPathSpeed'));
  project.robot.imu.orientationConfirmed = true;
  project.pedroRuntime = { maxDrivePower: 0, headingDeadbandDegrees: 180, useSavedCalibration: false, requireSavedCalibration: true };
  assert.equal(calibrationBasis(project), basis);
  assert.notEqual(configurationHash(project), config);
  assert.deepEqual(errors(project).map(issue => issue.path).sort(), ['pedroRuntime.headingDeadbandDegrees','pedroRuntime.requireSavedCalibration']);
  project.robot.imu.mountingMode = 'arbitrary';
  assert.ok(errors(project).some(issue => issue.path === 'robot.imu.rotationDegrees'));
  project.robot.imu.rotationDegrees = { z: 87, y: -3, x: 11 };
  const tilted = calibrationBasis(project);
  assert.notEqual(tilted, basis);
  project.robot.imu.logoFacing = project.robot.imu.usbFacing;
  assert.equal(calibrationBasis(project), tilted);
  assert.ok(!errors(project).some(issue => issue.path.startsWith('robot.imu')));
});

test('saved profile identity round-trips and limits storage to the app tuning directory', () => {
  const project = pedroExampleProject();
  assert.equal(pedroRuntimeSettings(project).savedProfileId, 'ftcplan');
  const basis = calibrationBasis(project);
  const previousConfig = configurationHash(project);
  project.pedroRuntime = { savedProfileId: 'test-rig-7' };
  assert.equal(parseProject(serializeProject(project)).pedroRuntime?.savedProfileId, 'test-rig-7');
  assert.equal(calibrationBasis(project), basis);
  assert.notEqual(configurationHash(project), previousConfig);
  assert.deepEqual(errors(project), []);
  for (const id of ['', '../rig', '/test', 'a/b', 'rig.7', 'Rig', 'x'.repeat(49)]) {
    project.pedroRuntime.savedProfileId = id;
    assert.ok(errors(project).some(issue => issue.path === 'pedroRuntime.savedProfileId'));
  }
});

test('active passive encoder channels are unique and cannot be powered through a mechanism alias', () => {
  const project = pedroExampleProject();
  project.robot.localization.type = 'tracking-wheels';
  for (const pod of project.robot.localization.pods) {
    pod.countsPerRevolution = 1024;
    pod.encoderSource = { hub: 'test-hub', channel: 2 };
  }
  const intake = createDevice(project, 'intake');
  Object.assign(intake, { enabled: true, hardwareName: 'differentAlias', hub: 'test-hub', port: 2 });
  project.robot.devices = [intake];
  assert.ok(errors(project).some(issue => issue.path === 'robot.devices.0.port'));
  assert.ok(errors(project).some(issue => issue.path === 'robot.localization.pods.1.encoderSource.channel'));
  project.robot.devices[0].hub = 'Other Hub';
  project.robot.localization.pods[1].encoderSource!.channel = 0;
  project.pedroCalibration!.basis = calibrationBasis(project);
  assert.deepEqual(errors(project), []);
});
test('a pod sharing a drive motor channel uses the same hardware name and wiring', () => {
  const project = pedroExampleProject();
  const {localization, drive} = project.robot;
  localization.type = 'tracking-wheels';
  for (const pod of localization.pods) pod.countsPerRevolution = 1024;
  const host = drive.motors.frontLeft;
  const source = {hardwareName:host.name, hub:host.hub!, channel:host.port!};
  localization.pods[0].encoderSource = source;
  project.pedroCalibration!.basis = calibrationBasis(project);
  assert.deepEqual(errors(project), []);
  source.hardwareName = 'anotherChannel';
  assert.ok(errors(project).some(issue => issue.path === 'robot.localization.pods.0.encoderSource.hardwareName'));
  source.hardwareName = host.name;
  source.hub = 'Another Hub';
  assert.ok(errors(project).some(issue => issue.path === 'robot.localization.pods.0.encoderSource.hub'));
  delete host.hub;
  delete host.port;
  project.pedroCalibration!.basis = calibrationBasis(project);
  assert.deepEqual(errors(project), [], 'Optional drive wiring notes are unnecessary for a binding by hardware name');
});
test('endpoint moves carry adjacent handles and smoothing aligns the outgoing tangent',()=>{
  const project=pedroExampleProject();
  moveRoutePoint(project,0,20,-38);
  const a=project.routine.steps[0],b=project.routine.steps[1];
  assert.ok(a.type==='bezier'&&b.type==='bezier');
  assert.deepEqual(a.control2,{x:4,y:-38});assert.deepEqual(b.control1,{x:36,y:-38});
  b.control1.y+=20;
  assert.ok(validateProject(project).some(issue=>issue.message.includes('tangents differ')));
  smoothBezierJoin(project,1);assert.equal(b.control1.y,-38);
  assert.ok(!validateProject(project).some(issue=>issue.message.includes('tangents differ')));
});

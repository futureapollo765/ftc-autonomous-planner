import assert from 'node:assert/strict';
import test from 'node:test';
import { calibrationBasis, pedroExampleProject, pedroRuntimeSettings, type Project } from '../project/index.ts';
import { exportPedroBundle, exportPedroProgram } from './index.ts';

const javaPath='TeamCode/src/main/java/org/firstinspires/ftc/teamcode/ftcplan/';
test('Pedro export requires independent calibration and includes reviewable geometry warnings', async()=>{
  const project=pedroExampleProject();
  project.pedroCalibration!.headingP=null;
  await assert.rejects(exportPedroBundle(project),/headingP/);
  project.pedroCalibration!.headingP=1.5;
  project.routine.steps=[{type:'bezier',x:0,y:0,control1:{x:-48,y:-20},control2:{x:-20,y:0},headingMode:'tangent'}];
  const bundle=await exportPedroBundle(project);
  const manifest=JSON.parse(bundle['manifest.json']);
  assert.equal(manifest.dependencies.pedroCore,'3.0.2');
  assert.ok(manifest.warnings.some((warning:{message:string})=>warning.message.includes('heading discontinuity')));
  assert.match(bundle['INTEGRATION.md'],/heading discontinuity/);
});

test('tracking exports derive offsets from geometry and do not consume Road Runner calibration',async()=>{
  const project=pedroExampleProject();
  project.robot.localization.type='tracking-wheels';
  project.robot.localization.pods[0].x=5;project.robot.localization.pods[0].y=-4;
  project.robot.localization.pods[0].rollingDirection=Math.PI/2;
  for(const pod of project.robot.localization.pods){pod.countsPerRevolution=8192;pod.signedOffset=999;}
  project.robot.localization.pods[1].rollingDirection=0;
  for(const key of Object.keys(project.calibration))if(!['basis','provenance'].includes(key))(project.calibration as Record<string,unknown>)[key]=null;
  project.calibration.provenance='unknown';project.calibration.basis=null;
  project.pedroCalibration!.basis=calibrationBasis(project);
  const bundle=await exportPedroBundle(project);
  const config=bundle[javaPath+'PlannedPedroConfig.java'];
  assert.match(config,/POD_OFFSETS = new double\[\]\{5\.0, /);
  assert.doesNotMatch(config,/999\.0|AXIAL_GAIN|K_V/);
  for(const [name,source] of Object.entries(bundle))if(name.endsWith('.java'))assert.doesNotMatch(source,/com\.acmerobotics\.roadrunner/);
  const reordered=JSON.parse(JSON.stringify(project,(_key,value)=>value&&typeof value==='object'&&!Array.isArray(value)?Object.fromEntries(Object.entries(value).reverse()):value)) as Project;
  assert.deepEqual(await exportPedroBundle(reordered),bundle);
});


test('each project exports its own mounting, arming, source tuning and autonomous policy', async () => {
  const project = pedroExampleProject();
  project.robot.imu = {
    ...project.robot.imu, name: 'tiltedHub', mountingMode: 'arbitrary',
    rotationDegrees: {z: -15, y: 33, x: 21.5}, orientationConfirmed: false,
  };
  project.robot.devices = [];
  project.calibration.basis = calibrationBasis(project);
  project.pedroCalibration!.forwardSecondaryP = .0625;
  project.pedroCalibration!.basis = calibrationBasis(project);
  project.pedroRuntime = {
    ...pedroRuntimeSettings(project), maxDrivePower: .35, headingKpLimit: 1.25,
    headingDeadbandDegrees: .1, maxHeadingFeedback: .125, driveStartupPowerPerSecond: .5,
    useSavedCalibration: false, savedProfileId: 'test-rig-7',
  };
  const bundle = await exportPedroBundle(project);
  const config = bundle[javaPath + 'PlannedPedroConfig.java'];
  for (const [name, value] of Object.entries({
    IMU_NAME: '"tiltedHub"', IMU_USE_ARBITRARY_ORIENTATION: 'true', IMU_ORIENTATION_CONFIRMED: 'false',
    IMU_ROTATION_Z_DEGREES: '-15.0', IMU_ROTATION_Y_DEGREES: '33.0', IMU_ROTATION_X_DEGREES: '21.5',
    FORWARD_SECONDARY_P: '0.0625', MAX_DRIVE_POWER: '0.35', HEADING_KP_LIMIT: '1.25',
    HEADING_DEADBAND_DEGREES: '0.1', MAX_HEADING_FEEDBACK: '0.125', DRIVE_STARTUP_POWER_PER_SECOND: '0.5',
    USE_SAVED_CALIBRATION: 'false', SAVED_PROFILE_ID: '"test-rig-7"',
  })) assert.ok(config.includes(` ${name} = ${value};`), name);
  assert.ok(bundle[javaPath + 'PlannedDevices.java']);
  assert.ok(bundle[javaPath + 'PlannerSensorCheck.java']);
  assert.match(bundle['INTEGRATION.md'], /no enabled mechanism devices/);
  assert.ok(bundle['INTEGRATION.md'].includes('files/test-rig-7-tuning/foresight-v1.properties'));
});

test('a setup with global speed exposes the full runner API for later per-move exports', async () => {
  const project = pedroExampleProject();
  project.routine = {start: {x: 1, y: 2, heading: 0}, steps: [{type: 'line', x: 20, y: 2}]};
  const setup = await exportPedroBundle(project);
  assert.ok(setup[javaPath + 'PedroRoutine.java']);
  assert.match(setup[javaPath + 'PlannedPedroRoute.java'], /static Path withSpeed\(Path path,/);
  assert.match(setup[javaPath + 'PlannedPedroAuto.java'], /paths = routine.paths.apply\(robot.routeSpeedConstraint\(\)\)/);
  for (const name of ['Path', 'Pose', 'Line', 'Vector2D', 'AtomicPath', 'CompoundPath', 'BezierCurve', 'Autonomous']) {
    const { filename, source } = exportPedroProgram(project, name);
    assert.equal(filename, name + '.java');
    assert.ok(source.includes(name + '::paths'));
    assert.ok(source.includes('super(createRoutine());'));
    assert.ok(!source.includes('super();'));
    assert.ok(!source.includes('PlannedPedroRoute::paths'));
    assert.ok(!new RegExp('^import [^;]+\\.' + name + ';$', 'm').test(source));
    assert.ok(source.includes('PlannedPedroRoute.withSpeed;'));
    assert.ok(source.includes('velocityLimit, ' + project.limits.maxWheelVel + '.0)'));
  }
});

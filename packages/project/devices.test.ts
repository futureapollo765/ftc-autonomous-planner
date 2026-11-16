import assert from 'node:assert/strict';
import test from 'node:test';
import { calibrationBasis, configurationHash, parseProject, pedroExampleProject, serializeProject, validateProject } from './index.ts';
import { createDevice, defaultDeviceCommand } from './devices.ts';

const errors = (project:ReturnType<typeof pedroExampleProject>) => validateProject(project,'export').filter(issue=>issue.severity==='error');
test('device drafts round-trip without hardware guesses or invalidating drive tuning',()=>{
  const project=pedroExampleProject(), basis=calibrationBasis(project), configuration=configurationHash(project);
  const legacy=serializeProject(project);
  assert.ok(!('devices' in parseProject(legacy).robot));
  const flywheel=createDevice(project,'flywheel');
  project.robot.devices=[flywheel];
  assert.equal(flywheel.enabled,false); assert.equal(flywheel.hardwareName,'');
  assert.deepEqual(errors(project),[]);
  assert.equal(calibrationBasis(project),basis);
  assert.notEqual(configurationHash(project),configuration);
  assert.deepEqual(parseProject(serializeProject(project)),project);
  flywheel.enabled=true;flywheel.hardwareName='flywheel';
  assert.ok(errors(project).some(issue=>issue.path.endsWith('countsPerRevolution')));
});
test('device actions require existing enabled devices, correct modes and bounded values',()=>{
  const project=pedroExampleProject();
  const intake=createDevice(project,'intake');
  project.robot.devices=[intake];intake.enabled=true;intake.hardwareName='intake';
  project.routine.steps.unshift({...defaultDeviceCommand(intake),value:0.75});
  assert.deepEqual(errors(project),[]);
  if(intake.kind!=='motor')throw new Error('Expected motor');
  intake.maxPower=0.5;
  assert.ok(errors(project).some(issue=>issue.message.includes('power')));
  intake.maxPower=1;intake.mode='velocity';intake.maxRpm=5000;intake.countsPerRevolution=28;
  assert.ok(errors(project).some(issue=>issue.message.includes('velocity commands')));
  project.routine.steps[0]={type:'device',deviceId:intake.id,command:'velocity',value:4000};
  assert.deepEqual(errors(project),[]);
  intake.enabled=false;
  assert.ok(errors(project).some(issue=>issue.message.includes('Enable and configure')));
  project.robot.devices=[];
  assert.ok(errors(project).some(issue=>issue.message.includes('removed or is missing')));
  assert.notEqual(createDevice(project,'motor').id,intake.id,'Deleted device actions must never silently bind to a new device');
});
test('device names cannot alias drive, IMU, active pod or other enabled outputs',()=>{
  const project=pedroExampleProject();
  const motor=createDevice(project,'motor');motor.enabled=true;project.robot.devices=[motor];
  for(const hardwareName of ['frontLeft', project.robot.imu.name]){
    motor.hardwareName=hardwareName;
    assert.ok(errors(project).some(issue=>issue.path==='robot.devices.0.hardwareName'));
  }
  project.robot.localization.type='tracking-wheels';
  motor.hardwareName=project.robot.localization.pods[0].name;
  assert.ok(errors(project).some(issue=>issue.path==='robot.devices.0.hardwareName'));
  motor.hardwareName='intake';
  project.robot.devices.push({...motor,id:'other'});
  assert.ok(errors(project).some(issue=>issue.path==='robot.devices.1.hardwareName'));
});
test('servo limits and optional completion position are explicit',()=>{
  const project=pedroExampleProject();
  const servo=createDevice(project,'servo');project.robot.devices=[servo];
  servo.enabled=true;servo.hardwareName='claw';
  if(servo.kind!=='servo')throw new Error('Expected servo');
  servo.minPosition=.2;servo.maxPosition=.8;
  project.routine.steps=[{type:'device',deviceId:servo.id,command:'position',value:.5}];
  assert.deepEqual(errors(project),[]);
  project.routine.steps=[{type:'device',deviceId:servo.id,command:'stop'}];
  assert.ok(errors(project).some(issue=>issue.message.includes('stop position')));
  servo.stopPosition=.2;assert.deepEqual(errors(project),[]);
  servo.stopPosition=0;assert.ok(errors(project).some(issue=>issue.path.endsWith('stopPosition')));
});

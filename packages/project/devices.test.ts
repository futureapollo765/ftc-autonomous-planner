import assert from 'node:assert/strict';
import test from 'node:test';
import { calibrationBasis, configurationHash, parseProject, pedroExampleProject, serializeProject, validateProject } from './index.ts';
import { createActuatorGroup, createDevice, defaultDeviceCommand, expandDeviceAction, newGroupMember } from './devices.ts';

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

test('group commands scale physical outputs, round trip with markers and retain missing references', () => {
  const project = pedroExampleProject();
  const motor = createDevice(project, 'motor');
  if (motor.kind !== 'motor') throw Error('Expected motor');
  motor.enabled = true; motor.hardwareName = 'axisA'; motor.maxPower = .8;
  project.robot.devices = [motor];
  const roller = createDevice(project, 'continuous-servo');
  if (roller.kind !== 'continuous-servo') throw Error('Expected CR servo');
  roller.enabled = true; roller.hardwareName = 'axisB'; roller.maxPower = .4;
  project.robot.devices.push(roller);
  const group = createActuatorGroup(project);
  group.members = [{deviceId:motor.id, scale:1}, {deviceId:roller.id, scale:-.5}];
  project.robot.actuatorGroups = [group];
  const action = {type:'device' as const, deviceId:group.id, command:'power' as const, value:.5};
  project.routine.steps = [{type:'line', x:0, y:5, markers:[{id:'mark', progress:.6, deviceId:group.id, command:'power', value:.5}]},
    {type:'device', deviceId:group.id, command:'stop'}];
  assert.deepEqual(errors(project), []);
  assert.deepEqual(parseProject(serializeProject(project)), project);
  assert.deepEqual(expandDeviceAction(project,action).map(step=>[step.deviceId,step.value]), [[motor.id,.4],[roller.id,-.1]]);
  assert.deepEqual(expandDeviceAction(project,{...action,command:'stop'}).map(step=>step.command), ['stop','stop']);
  project.routine.steps.push({...action,value:1.1});
  assert.ok(errors(project).some(issue=>issue.path==='routine.steps.2.value'));
  group.members.push({...group.members[0]});
  assert.ok(errors(project).some(issue=>issue.path==='robot.actuatorGroups.0.members.2.deviceId'));
  group.members.pop();
  roller.enabled = false;
  assert.ok(errors(project).some(issue=>issue.path==='robot.actuatorGroups.0.members.1.deviceId'));
  project.robot.devices.shift();
  assert.ok(errors(project).some(issue=>issue.path==='robot.actuatorGroups.0.members.0.deviceId'));
  assert.notEqual(createDevice(project,'motor').id,motor.id);
  project.robot.actuatorGroups = [];
  assert.notEqual(createActuatorGroup(project).id,group.id);
  assert.ok(errors(project).some(issue=>issue.path==='routine.steps.0.markers.0.deviceId'));
});

test('mixed group maps signed RPM and positional endpoints and only resets configured servos on stop', () => {
  const project = pedroExampleProject();
  const wheel = createDevice(project, 'flywheel');
  if (wheel.kind !== 'motor') throw Error('Expected motor');
  Object.assign(wheel,{enabled:true,hardwareName:'wheel',countsPerRevolution:50,maxRpm:2000});
  project.robot.devices = [wheel];
  const servo = createDevice(project, 'servo');
  if (servo.kind !== 'servo') throw Error('Expected positional servo');
  Object.assign(servo,{enabled:true,hardwareName:'pivot',minPosition:.1,maxPosition:.9});
  project.robot.devices.push(servo);
  const group = createActuatorGroup(project);
  project.robot.actuatorGroups = [group];
  group.members = [newGroupMember(wheel), newGroupMember(servo)];
  assert.equal(errors(project).filter(issue=>issue.path.includes('position.')).length, 2);
  group.members = [{deviceId:wheel.id, scale:-.7, command:'velocity'},
    {deviceId:servo.id, position:{negative:.9, positive:.2}}];
  assert.deepEqual(errors(project),[]);
  assert.deepEqual(parseProject(serializeProject(project)).robot.actuatorGroups,[group]);
  const drive = (input:number) => expandDeviceAction(project, {type:'device',deviceId:group.id,command:'power',value:input});
  assert.deepEqual(drive(1).map(step=>[step.command,step.value]),[['velocity',-1400],['position',.2]]);
  assert.equal(drive(-1)[1].value,.9);
  assert.equal(drive(0)[1].value,.55);
  const stop = () => expandDeviceAction(project,{type:'device',deviceId:group.id,command:'stop'});
  assert.deepEqual(stop().map(step=>step.deviceId),[wheel.id]);
  servo.stopPosition = .3;
  assert.deepEqual(stop().map(step=>step.deviceId),[wheel.id,servo.id]);
  group.members[1] = {deviceId:servo.id,position:{negative:.91,positive:.1}};
  assert.ok(errors(project).some(issue=>issue.path.endsWith('position.negative')));
  group.members[0] = {deviceId:wheel.id,scale:1};
  assert.ok(errors(project).some(issue=>issue.path==='robot.actuatorGroups.0.members.0.deviceId'));
});

import test from 'node:test';
import assert from 'node:assert/strict';
import { exampleProject, pedroExampleProject, parseProject, serializeProject, validateProject, withPedroAssumptions, pedroCalibrationStatus, calibrationBasis } from './index.ts';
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
  assert.ok(errors(project).some(issue=>issue.path==='pedroCalibration.forwardQuadraticBrake'));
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

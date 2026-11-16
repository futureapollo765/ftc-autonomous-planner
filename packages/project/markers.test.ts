import assert from 'node:assert/strict';
import test from 'node:test';
import { moveRoutePoint, smoothBezierJoin } from '../geometry/curves.ts';
import { createDevice } from './devices.ts';
import { calibrationBasis, configurationHash, parseProject, pedroExampleProject, projectHash, serializeProject, validateProject } from './index.ts';
import { createPathMarker, movePathMarker, pathMarkers, updatePathMarkerCommand } from './markers.ts';

function fixture() {
  const project=pedroExampleProject();
  const intake=createDevice(project,'intake');
  intake.enabled=true;intake.hardwareName='intake';
  project.robot.devices=[intake];
  project.routine={start:{x:0,y:0,heading:0},steps:[
    {type:'line',x:24,y:0},
    {type:'bezier',x:48,y:24,control1:{x:32,y:0},control2:{x:40,y:24},headingMode:'constant'},
    {type:'wait',seconds:1},
  ]};
  const marker=createPathMarker(project,intake,.25,{type:'device',deviceId:intake.id,command:'power',value:.7});
  const first=project.routine.steps[0];
  if('x' in first)first.markers=[marker];
  return {project,intake,marker};
}
const errors=(project:ReturnType<typeof pedroExampleProject>)=>validateProject(project,'export').filter(issue=>issue.severity==='error');

test('path markers round-trip and only change route revisions',()=>{
  const legacy=pedroExampleProject();
  assert.equal(serializeProject(parseProject(serializeProject(legacy))),serializeProject(legacy));
  assert.ok(!serializeProject(legacy).includes('"markers"'));
  const {project,marker}=fixture();
  const basis=calibrationBasis(project), configuration=configurationHash(project), revision=projectHash(project);
  marker.progress=.75;
  marker.value=.4;
  assert.notEqual(projectHash(project),revision);
  assert.equal(configurationHash(project),configuration);
  assert.equal(calibrationBasis(project),basis);
  assert.deepEqual(parseProject(serializeProject(project)),project);
  assert.deepEqual(errors(project),[]);
});

test('curve edits, step reordering and marker transfers retain action identity and payload',()=>{
  const {project,marker,intake}=fixture();
  assert.equal(movePathMarker(project,marker.id,1,.6),true);
  moveRoutePoint(project,1,54,30);
  smoothBezierJoin(project,1);
  assert.deepEqual(pathMarkers(project),[{stepIndex:1,marker:{id:marker.id,progress:.6,deviceId:intake.id,command:'power',value:.7}}]);
  const moved=project.routine.steps.splice(1,1)[0];
  project.routine.steps.unshift(moved);
  assert.equal(pathMarkers(project)[0].stepIndex,0);
  assert.equal(movePathMarker(project,marker.id,2,.1),false,'waits cannot carry markers');
  assert.equal(movePathMarker(project,'missing',1,.1),false);
  updatePathMarkerCommand(marker,{type:'device',deviceId:intake.id,command:'stop'});
  assert.deepEqual(marker,{id:marker.id,progress:.6,deviceId:intake.id,command:'stop'});
  assert.notEqual(createPathMarker(project,intake,.6).id,marker.id);
});

test('marker validation rejects bad anchors, duplicate identities and invalid device commands',()=>{
  const {project,marker,intake}=fixture();
  for(const progress of [-.001,1.001]) {
    marker.progress=progress;
    assert.ok(errors(project).some(issue=>issue.path==='routine.steps.0.markers.0.progress'));
  }
  for(const progress of [0,1]) {marker.progress=progress;assert.deepEqual(errors(project),[]);}
  const second=project.routine.steps[1];
  if('x' in second)second.markers=[{...marker}];
  assert.ok(errors(project).some(issue=>issue.path==='routine.steps.1.markers.0.id'));
  if('x' in second)delete second.markers;
  marker.id='bad marker';
  assert.ok(errors(project).some(issue=>issue.path.endsWith('markers.0.id')));
  marker.id='marker-1';
  marker.value=1.1;
  assert.ok(errors(project).some(issue=>issue.path.endsWith('markers.0.value')));
  marker.command='velocity';marker.value=100;
  assert.ok(errors(project).some(issue=>issue.path.endsWith('markers.0.command')));
  marker.command='power';marker.value=.5;intake.enabled=false;
  assert.ok(errors(project).some(issue=>issue.path.endsWith('markers.0.deviceId')));
  project.robot.devices=[];
  assert.ok(errors(project).some(issue=>issue.message.includes('removed or is missing')));
  assert.notEqual(createDevice(project,'intake').id,intake.id,'new devices cannot capture orphaned marker references');
});

test('markers reject malformed saved commands rather than silently dropping their intent',()=>{
  const {project,marker}=fixture();
  const data=JSON.parse(serializeProject(project));
  data.routine.steps[0].markers[0].progress='50%';
  assert.throws(()=>parseProject(JSON.stringify(data)),/progress/);
  marker.command='stop';
  assert.ok(errors(project).some(issue=>issue.message.includes('does not take a value')));
  delete marker.value;
  assert.deepEqual(errors(project),[]);
  marker.command='power';
  assert.ok(errors(project).some(issue=>issue.message.includes('Enter the device command value')));
});

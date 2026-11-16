import assert from 'node:assert/strict';
import test from 'node:test';
import { calibrationBasis, pedroExampleProject, type Project } from '../project/index.ts';
import { exportPedroBundle } from './index.ts';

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

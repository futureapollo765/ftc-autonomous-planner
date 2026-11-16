import assert from 'node:assert/strict';
import test from 'node:test';
import { pedroExampleProject } from '../project/index.ts';
import { markerPaths, nearestPathPoint, pathMarkerPosition } from './markers.ts';

test('marker snapping uses local path distance and honors attached paths at crossings', () => {
  const paths = [
    {stepIndex:0,samples:[{progress:0,x:-10,y:0},{progress:1,x:10,y:0}]},
    {stepIndex:2,samples:[{progress:0,x:0,y:-10},{progress:1,x:0,y:10}]},
  ];
  assert.deepEqual(pathMarkerPosition(paths,0,.75),{x:5,y:0});
  assert.deepEqual(nearestPathPoint(paths,{x:3,y:2}),{stepIndex:0,progress:.65,x:3,y:0,distance:2});
  assert.equal(nearestPathPoint(paths,{x:0,y:0},{stepIndex:2})?.stepIndex,2);
  assert.equal(nearestPathPoint(paths,{x:0,y:20})?.progress,1);
  assert.equal(nearestPathPoint(paths,{x:Number.NaN,y:0}),undefined);
});

test('a self-crossing curve retains the nearest attached progress on a geometric tie', () => {
  const path = { stepIndex: 0, samples: [
    { progress: 0, x: -10, y: -10 }, { progress: .3, x: 10, y: 10 },
    { progress: .6, x: -10, y: 10 }, { progress: 1, x: 10, y: -10 },
  ] };
  assert.equal(nearestPathPoint([path], { x: 0, y: 0 }, { stepIndex: 0, progress: .75 })?.progress, .8);
  assert.equal(nearestPathPoint([path], { x: 0, y: 0 }, { stepIndex: 0, progress: .1 })?.progress, .15);
});

test('marker positions use actual backend path metadata when it is available', () => {
  const project=pedroExampleProject();
  const samples=[{progress:0,x:-48,y:-40},{progress:.5,x:-20,y:-32},{progress:1,x:16,y:-40}];
  const paths=markerPaths(project,[{stepIndex:0,samples}]);
  assert.equal(paths[0].approximate,false);
  assert.deepEqual(pathMarkerPosition(paths,0,.5),{x:-20,y:-32});
  assert.equal(paths[1].approximate,true);
});

test('offline cubic marker fractions measure geometric distance rather than curve parameter', () => {
  const project=pedroExampleProject();
  project.routine={start:{x:0,y:0,heading:0},steps:[
    {type:'bezier',x:30,y:0,control1:{x:1,y:0},control2:{x:2,y:0},headingMode:'constant'},
  ]};
  const paths=markerPaths(project);
  assert.equal(paths[0].approximate,true);
  assert.ok(Math.abs(pathMarkerPosition(paths,0,.5)!.x-15)<1e-10);
  assert.ok(Math.abs(nearestPathPoint(paths,{x:15,y:1})!.progress-.5)<1e-10);
  assert.deepEqual(pathMarkerPosition(paths,0,0),{x:0,y:0});
  assert.deepEqual(pathMarkerPosition(paths,0,1),{x:30,y:0});
});

test('invalid compiled metadata falls back and zero-length paths cannot capture a marker', () => {
  const project=pedroExampleProject();
  project.routine={start:{x:0,y:0,heading:0},steps:[{type:'line',x:0,y:0},{type:'line',x:10,y:0}]};
  const paths=markerPaths(project,[{stepIndex:1,samples:[{progress:0,x:0,y:0},{progress:1,x:Infinity,y:0}]}]);
  assert.deepEqual(paths.map(path=>path.stepIndex),[1]);
  assert.equal(nearestPathPoint(paths,{x:4,y:0})?.progress,.4);
});

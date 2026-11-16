import assert from 'node:assert/strict';
import test from 'node:test';
import { cubicStationaryParameter, smoothBezierJoin } from './curves.ts';
import { pedroExampleProject } from '../project/index.ts';

test('cubic derivative validation finds stationary points between uniform sample positions', () => {
  const root = 0.371;
  const parameter = cubicStationaryParameter(
    {x: 0, y: 0}, {x: root * root / 3, y: 0},
    {x: (2 * root * root - root) / 3, y: 0}, {x: root * root - root + 1 / 3, y: 0},
  );
  assert.ok(parameter !== undefined && Math.abs(parameter - root) < 1e-5);
});

test('cubic derivative validation rejects almost stationary tangents without rejecting regular near-axis paths', () => {
  assert.ok(cubicStationaryParameter({x: 0, y: 0}, {x: 1, y: 0}, {x: 0, y: 1e-10}, {x: 1, y: 0}) !== undefined);
  assert.equal(cubicStationaryParameter({x: 0, y: 0}, {x: 1, y: 1e-10}, {x: 2, y: -1e-10}, {x: 3, y: 0}), undefined);
});

test('cubic derivative validation accepts regular loops and inflected curves', () => {
  assert.equal(cubicStationaryParameter({x: 0, y: 0}, {x: 12, y: 12}, {x: -12, y: 12}, {x: 0, y: 0}), undefined);
  assert.equal(cubicStationaryParameter({x: 0, y: 0}, {x: 0, y: 30}, {x: 30, y: -30}, {x: 30, y: 0}), undefined);
  assert.equal(cubicStationaryParameter({x: -1e300, y: 0}, {x: 0, y: 1e300}, {x: 1e300, y: 1e300}, {x: 1e300, y: 0}), undefined);
});

test('smoothing restarts along the accumulated body heading after a turn or wait', () => {
  const project = pedroExampleProject();
  project.routine = {
    start: {x: 0, y: 0, heading: 0},
    steps: [
      {type: 'bezier', x: 12, y: 12, control1: {x: 6, y: 0}, control2: {x: 12, y: 6}, headingMode: 'linear', endHeading: Math.PI / 2},
      {type: 'turn', angle: 3 * Math.PI},
      {type: 'wait', seconds: 1},
      {type: 'bezier', x: 24, y: -12, control1: {x: 18, y: 12}, control2: {x: 24, y: -6}, headingMode: 'constant'},
    ],
  };
  smoothBezierJoin(project, 3);
  const step = project.routine.steps[3];
  if (step.type !== 'bezier') throw new Error('Expected cubic');
  assert.ok(Math.abs(step.control1.x - 12) < 1e-8);
  assert.ok(Math.abs(step.control1.y - 6) < 1e-8);
});

test('smoothing follows the final tangent heading after a stopped tangent curve', () => {
  const project = pedroExampleProject();
  project.routine = {
    start: {x: 0, y: 0, heading: 0},
    steps: [
      {type: 'bezier', x: 12, y: 12, control1: {x: 6, y: 0}, control2: {x: 12, y: 6}, headingMode: 'tangent'},
      {type: 'turn', angle: -Math.PI / 2},
      {type: 'bezier', x: 24, y: 24, control1: {x: 12, y: 18}, control2: {x: 24, y: 18}, headingMode: 'constant'},
    ],
  };
  smoothBezierJoin(project, 2);
  const step = project.routine.steps[2];
  if (step.type !== 'bezier') throw new Error('Expected cubic');
  assert.deepEqual(step.control1, {x: 18, y: 12});
});

test('device commands restart smoothing along body heading at a new motion block', () => {
  const project=pedroExampleProject();
  project.routine={start:{x:0,y:0,heading:0},steps:[
    {type:'line',x:0,y:12},
    {type:'device',deviceId:'intake',command:'stop'},
    {type:'bezier',x:12,y:24,control1:{x:0,y:18},control2:{x:12,y:18},headingMode:'constant'},
  ]};
  smoothBezierJoin(project,2);
  const curve=project.routine.steps[2];
  assert.ok(curve.type==='bezier');
  assert.deepEqual(curve.control1,{x:6,y:12});
});

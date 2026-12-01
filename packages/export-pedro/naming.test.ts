import assert from 'node:assert/strict';
import test from 'node:test';
import { pedroProgramName } from './naming.ts';
import { exportPedroProgram, pedroTemplateNames } from './core.ts';
import { createProgramFixtures } from '../../fixtures/pedro/project.ts';

test('a Pedro program keeps its menu title, and valid Java class names retain their exact spelling', () => {
  for (const title of ['BlueHive', 'aRoute', '_2026', '$One', 'RÉcolte', '東京', 'Auto', 'Autonomous', 'Pose']) {
    assert.deepEqual(pedroProgramName(title), {title, className:title, filename:title + '.java'});
  }
  for (const [title, className] of [
    ['Blue Hive', 'BlueHive'], ['20INTest', 'Auto20INTest'], ['Blue / blue-2!', 'BlueBlue2'],
    ['class', 'AutoClass'], ['true', 'AutoTrue'], ['record', 'AutoRecord'], ['_', 'Auto_'],
  ]) {
    assert.deepEqual(pedroProgramName(title), {title, className, filename:className + '.java'});
  }
});

test('re-export of a known title is allowed, and conflicts explain which program owns the filename', () => {
  assert.equal(pedroProgramName('Blue Hive', ['Blue Hive']).error, undefined);
  assert.match(pedroProgramName('BlueHive', ['Blue Hive']).error!, /“Blue Hive” already uses BlueHive\.java/);
  assert.match(pedroProgramName('bluehive', ['Blue Hive']).error!, /“Blue Hive”/);
  assert.match(pedroProgramName('Cafe\u0301', ['Café']).error!, /Café/);
  for (const title of [...pedroTemplateNames, 'Planned Pedro Route', 'PedRoRoutine', 'PlannedDevices', 'TrackingWheelMath'])
    assert.ok(pedroProgramName(title).error, title);
  assert.match(pedroProgramName('PlannedPedroRoute$Marker').error!, /PlannedPedroRoute/);
  for (const title of ['Dense$PlannerRouteData0', 'Dense$plannerroutedata13']) {
    assert.match(pedroProgramName(title).error!, /nested class name generated for large routes/);
  }
  for (const title of ['PlannerRouteData0', 'Dense$PlannerRouteData01', 'Dense$PlannerRouteData0Final']) {
    assert.equal(pedroProgramName(title).className, title);
    assert.equal(pedroProgramName(title).error, undefined);
  }
  assert.match(pedroProgramName('Math').error!, /shared runner/);
  assert.match(pedroProgramName('SecurityException').error!, /shared runner/);
  assert.match(pedroProgramName('FTC Planner Pedro Autonomous').error!, /FTC menu entry/);
});

test('names that cannot identify a Java download give an actionable error', () => {
  for (const title of ['', '  ', '?!', 'left\nright', 'blue\u200bHive', 'a'.repeat(255)]) {
    assert.ok(pedroProgramName(title).error, JSON.stringify(title));
  }
});

test('export allows long names up to the actual compiled filename limit', () => {
  const [project] = createProgramFixtures();
  const plain = '東'.repeat(83); // 249 UTF-8 bytes
  assert.equal(exportPedroProgram(project, plain).filename, plain + '.java');
  assert.match(pedroProgramName(plain + 'X').error!, /249 UTF-8 bytes.*\.class/);

  project.routine.steps.push(...Array.from({length:128}, () => ({type:'wait' as const, seconds:0.1})));
  const suffix = '$PlannerRouteData0.class';
  const max = 255 - suffix.length;
  const large = 'X'.repeat(max);
  assert.equal(exportPedroProgram(project, large).filename, large + '.java');
  assert.throws(() => exportPedroProgram(project, large + 'X'), error =>
    error instanceof Error && error.message.includes(max + ' UTF-8 bytes') && error.message.includes(suffix));
});

test('SDK system menu names are reserved, and other nonblank menu labels keep their spelling', () => {
  for (const title of ['$Stop$Robot$', '$custom$', '$']) {
    assert.match(pedroProgramName(title).error!, /FTC SDK reserves menu names/);
  }
  for (const title of ['$custom', 'custom$', '  Blue Hive  ']) {
    assert.equal(pedroProgramName(title).error, undefined);
    assert.equal(pedroProgramName(title).title, title);
  }
});

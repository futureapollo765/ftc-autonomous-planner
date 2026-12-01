import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { mkdtemp, rm, writeFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { delimiter, join } from 'node:path';
import test from 'node:test';
import { fileURLToPath } from 'node:url';
import { createProgramFixtures } from '../../fixtures/pedro/project.ts';
import { compileBrowserMotion } from '../planning/browser.ts';
import { resolvePedroProject } from '../planning/pedro.ts';
import { exportPedroProgram, generatePedroRoute } from './core.ts';

test('named and full setup routes run at the browser limits of 1,000 steps and 10,000 markers', {timeout:120_000}, async () => {
  const [project] = createProgramFixtures();
  const markers = Array.from({length:10_000}, (_, i) => ({
    id: 'mark-' + i, deviceId: 'device-1', command: 'power' as const,
    progress: i / 9999, value: 2 * (i / 9999) - 1,
  }));
  project.routine.start = {x:0, y:0, heading:0};
  project.routine.steps = Array.from({length:1_000}, (_, i) => {
    if (i >= 320 && i % 2 === 0) return {type:'wait', seconds:i / 1000};
    return {type:'line', x:(i + 1) / 32, y:0, ...(i === 0 ? {markers} : {})};
  });
  assert.equal(compileBrowserMotion(project).deviceEvents!.length, markers.length);
  // This title also exercises a potential collision with the first nested helper.
  const program = exportPedroProgram(project, 'PlannerRouteData0');
  const temp = await mkdtemp(join(tmpdir(), 'ftc-pedro-large-'));
  try {
    const route = generatePedroRoute(resolvePedroProject(project).motion);
    const sources = {
      [program.filename]:program.source,
      'PlannedPedroRoute.java':route,
      'Autonomous.java':'package com.qualcomm.robotcore.eventloop.opmode; public @interface Autonomous { String name(); String group(); }',
      'PlannedPedroAuto.java':'package org.firstinspires.ftc.teamcode.ftcplan; class PlannedPedroAuto { final PedroRoutine routine; PlannedPedroAuto(PedroRoutine r) { routine = r; } }',
      'LargeRouteCheck.java':`package org.firstinspires.ftc.teamcode.ftcplan;
import com.pedropathing.config.ConfigVar;
import com.pedropathing.paths.Path;
public class LargeRouteCheck {
    static void check(boolean condition) { if (!condition) throw new AssertionError(); }
    public static void main(String[] args) {
        checkRoute(new PlannerRouteData0().routine);
        checkRoute(PlannedPedroRoute.routine());
        int[][] steps = PlannedPedroRoute.stepIndices();
        check(steps.length == 341 && steps[0].length == 320);
        for (int i = 0; i < 320; i++) check(steps[0][i] == i);
        for (int p = 1; p < steps.length; p++) check(steps[p][0] == 319 + 2 * p);
    }
    static void checkRoute(PedroRoutine routine) {
        Path[] paths = routine.paths.apply(ConfigVar.of(30.0));
        check(paths.length == 341 && routine.kinds.length == 681);
        check(routine.commands.length == 681 && routine.deviceIds.length == 681);
        check(routine.markers.length == 341 && routine.reversalStops.length == 341);
        check(paths[0].getSegments().size() == 320);
        check(Math.abs(paths[0].endPose().x() - 10) < 1e-8);
        check(routine.kinds[0] == 0 && routine.markers[0].length == 10000);
        for (int i = 0; i < 10000; i++) {
            PlannedPedroRoute.Marker marker = routine.markers[0][i];
            check(marker.id.equals("mark-" + i) && marker.progress == i / 9999.0);
            check(marker.deviceId.equals("device-1") && marker.command.equals("power"));
            check(marker.value == 2 * (i / 9999.0) - 1 && marker.segmentIndex == 0);
        }
        for (int p = 1; p < paths.length; p++) {
            check(paths[p].getSegments().size() == 1 && routine.markers[p].length == 0);
            check(Math.abs(paths[p].endPose().x() - (320 + 2 * p) / 32.0) < 1e-8 && !routine.reversalStops[p]);
            check(routine.kinds[2 * p - 1] == 2 && routine.kinds[2 * p] == 0);
            check(routine.values[2 * p - 1] == (318 + 2 * p) / 1000.0);
        }
    }
}`,
    };
    await Promise.all(Object.entries(sources).map(([name, source]) => writeFile(join(temp, name), source)));
    const dependency = fileURLToPath(new URL('../../jvm/pedro-worker/.build/com.pedropathing-core-3.0.2.jar', import.meta.url));
    const worker = fileURLToPath(new URL('../../jvm/pedro-worker/worker.mjs', import.meta.url));
    execFileSync(process.execPath, [worker, 'build'], {stdio:'pipe'});
    execFileSync('javac', ['--release', '8', '-cp', dependency, '-d', temp,
      ...Object.keys(sources).map(name => join(temp, name)), fileURLToPath(new URL('./templates/PedroRoutine.java', import.meta.url))], {stdio:'pipe'});
    execFileSync('java', ['-cp', [temp, dependency].join(delimiter), 'org.firstinspires.ftc.teamcode.ftcplan.LargeRouteCheck'], {stdio:'pipe'});
  } finally {
    await rm(temp, {recursive:true, force:true});
  }
});

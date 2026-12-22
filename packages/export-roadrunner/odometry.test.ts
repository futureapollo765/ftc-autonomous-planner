import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { mkdtemp, mkdir, rm, writeFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import test from 'node:test';
import { acknowledgeCalibration, exampleProject, type Project } from '../project/index.ts';
import { trackingWheelModel, solveTrackingWheelMotion } from '../geometry/index.ts';
import { exportBundle } from './index.ts';

const packagePath = 'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/ftcplan/';

function trackingProject(): Project {
  const project = exampleProject();
  project.robot.geometry.poseOrigin = { x: 1, y: -2 };
  for (const wheel of Object.values(project.robot.geometry.wheels)) { wheel.x += 1; wheel.y -= 2; }
  project.robot.localization = {
    type: 'tracking-wheels',
    pods: [
      { name: 'forwardPod', encoderSource: {hardwareName:'frontLeft', hub:'', channel:null}, x: 3, y: 5, rollingDirection: 0.4, direction: -1, diameter: 2, countsPerRevolution: 8192, signedOffset: 999 },
      { name: 'odo2', x: -4, y: 1, rollingDirection: 1.9, direction: 1, diameter: 1.5, countsPerRevolution: 4096, signedOffset: 999 },
      { name: 'odo3', x: 6, y: -3, rollingDirection: -0.6, direction: -1, diameter: 2.1, countsPerRevolution: 2048, signedOffset: 999 },
    ],
  };
  return acknowledgeCalibration(project, 'assumed');
}

test('generated tracking-wheel math compensates offsets, arbitrary angles and unequal signed scales', async () => {
  const project = trackingProject();
  const model = trackingWheelModel(project.robot.localization.pods, project.robot.geometry.poseOrigin);
  const motions = [
    { x: 0, y: 0, rotation: 0.8 },
    { x: 0, y: 0, rotation: -0.9 },
    { x: 9, y: -4, rotation: 0 },
    { x: -7, y: 11, rotation: 0.6 },
    // The same solver consumes velocities. Preserve angular rates above pi rad/s.
    { x: 18, y: -6, rotation: 7 },
  ];
  const cases = motions.map(motion => {
    const rawTicks = model.map(pod => (pod.cos * motion.x + pod.sin * motion.y + pod.signedOffset * motion.rotation) / pod.inPerTick * pod.direction);
    const result = solveTrackingWheelMotion(project.robot.localization.pods, project.robot.geometry.poseOrigin, rawTicks, motion.rotation);
    assert.ok(Math.abs(result.x - motion.x) < 1e-9);
    assert.ok(Math.abs(result.y - motion.y) < 1e-9);
    return { ...motion, rawTicks };
  });
  const bundle = await exportBundle(project);
  const config = bundle[packagePath + 'PlannedRobotConfig.java'];
  assert.match(config, /USE_TRACKING_WHEELS = true/);
  assert.match(config, /POD_NAMES = new String\[\]\{"frontLeft", "odo2", "odo3"\}/);
  assert.doesNotMatch(config, /999\.0/);
  const temporary = await mkdtemp(join(tmpdir(), 'ftc-pod-parity-'));
  try {
    const namespace = join(temporary, 'org/firstinspires/ftc/teamcode/ftcplan');
    await mkdir(namespace, { recursive: true });
    for (const filename of ['TrackingWheelMath.java', 'PlannedRobotConfig.java']) {
      await writeFile(join(namespace, filename), bundle[packagePath + filename]);
    }
    const checksTwo = cases.map(motion => `
        check(twoWheels, new double[]{${motion.rawTicks.slice(0, 2).join(', ')}}, ${motion.rotation}, ${motion.x}, ${motion.y});`).join('');
    const checks = cases.map(motion => `
        check(math, new double[]{${motion.rawTicks.join(', ')}}, ${motion.rotation}, ${motion.x}, ${motion.y});`).join('');
    await writeFile(join(namespace, 'OdometryCheck.java'), `
package org.firstinspires.ftc.teamcode.ftcplan;
import static org.firstinspires.ftc.teamcode.ftcplan.PlannedRobotConfig.*;
public class OdometryCheck {
    static void check(TrackingWheelMath math, double[] rawTicks, double rotation, double expectedX, double expectedY) {
        double[] rolling = new double[rawTicks.length];
        for (int i = 0; i < rawTicks.length; i++) rolling[i] = rawTicks[i] * POD_DIRECTIONS[i] * POD_IN_PER_TICK[i];
        double[] result = math.solve(rolling, rotation);
        if (Math.abs(result[0] - expectedX) > 1e-9 || Math.abs(result[1] - expectedY) > 1e-9) throw new AssertionError("Incorrect offset compensation");
    }
    public static void main(String[] args) {
        TrackingWheelMath math = new TrackingWheelMath(POD_COS, POD_SIN, POD_OFFSETS);
        ${checks}
        TrackingWheelMath twoWheels = new TrackingWheelMath(java.util.Arrays.copyOf(POD_COS, 2), java.util.Arrays.copyOf(POD_SIN, 2), java.util.Arrays.copyOf(POD_OFFSETS, 2));
        ${checksTwo}
        try {
            new TrackingWheelMath(new double[]{1,1}, new double[]{0,0}, new double[]{0,0});
            throw new AssertionError("Parallel axes accepted");
        } catch (IllegalArgumentException expected) {}
        System.out.println("All generated tracking wheel cases passed");
    }
}
`);
    const javaHome = process.env.JAVA_HOME;
    execFileSync(javaHome ? join(javaHome, 'bin/javac') : 'javac', ['--release', '8', '-d', temporary,
      ...['TrackingWheelMath.java','PlannedRobotConfig.java','OdometryCheck.java'].map(filename => join(namespace, filename))], { stdio: 'pipe' });
    const output = execFileSync(javaHome ? join(javaHome, 'bin/java') : 'java', ['-cp', temporary, 'org.firstinspires.ftc.teamcode.ftcplan.OdometryCheck'], { encoding: 'utf8' });
    assert.match(output, /All generated tracking wheel cases passed/);
  } finally { await rm(temporary, { recursive: true, force: true }); }
});

test('drive encoder exports retain the legacy localization mode', async () => {
  const bundle = await exportBundle(exampleProject());
  assert.match(bundle[packagePath + 'PlannedRobotConfig.java'], /USE_TRACKING_WHEELS = false/);
  assert.match(bundle[packagePath + 'PlannedRobotConfig.java'], /POD_NAMES = new String\[\]\{\}/);
  assert.equal(Object.keys(bundle).length, 10);
});

test('Road Runner uses the same intrinsic ZYX mount when switching backends', async () => {
  const project = trackingProject();
  Object.assign(project.robot.imu, {mountingMode: 'arbitrary', rotationDegrees: {z: -82, y: 11, x: 32.5}, orientationConfirmed: true});
  const bundle = await exportBundle(acknowledgeCalibration(project, 'measured'));
  const config = bundle[packagePath + 'PlannedRobotConfig.java'];
  assert.match(config, /USE_ARBITRARY_IMU_MOUNT = true/);
  assert.match(config, /IMU_ROTATION_Z_DEGREES = -82\.0/);
  assert.match(config, /IMU_ROTATION_X_DEGREES = 32\.5/);
  assert.match(bundle[packagePath + 'PlannerMecanumDrive.java'], /RevHubOrientationOnRobot\.zyxOrientation\(/);
});

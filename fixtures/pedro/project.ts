import {
  acknowledgeCalibration, exampleProject, withPedroAssumptions, type Project,
} from '../../packages/project/index.ts';
import { createDevice } from '../../packages/project/devices.ts';

// A synthetic closed loop with distinct gains and signs exercises both exporters.
export function createSdkFixture(): Project {
  const base = exampleProject();
  base.name = 'Synthetic SDK integration test';
  base.robot.imu = {
    name: 'testImu', logoFacing: 'UP', usbFacing: 'FORWARD',
    mountingMode: 'arbitrary', rotationDegrees: { z: 90, y: 0, x: 30 }, orientationConfirmed: true,
  };
  base.robot.localization = {
    type: 'tracking-wheels',
    pods: [
      { name: 'testAxisA', x: 0, y: 2, rollingDirection: 0, direction: -1,
        diameter: 2, countsPerRevolution: 1024, signedOffset: -2 },
      { name: 'testAxisB', x: 5, y: 0, rollingDirection: Math.PI / 2, direction: 1,
        diameter: 1, countsPerRevolution: 512, signedOffset: 5 },
    ],
  };
  const motor = createDevice(base, 'motor');
  const servo = createDevice(base, 'continuous-servo');
  base.robot.devices = [
    { ...motor, enabled: true, id: 'device-1', hardwareName: 'testMotor', direction: -1 },
    { ...servo, enabled: true, id: 'test-output-b', hardwareName: 'testServo' },
  ];
  base.robot.actuatorGroups = [{
    id: 'test-pair', label: 'Paired axes',
    members: [{deviceId: 'device-1', scale: 1}, {deviceId: 'test-output-b', scale: -.5}],
  }];
  base.routine = {
    start: { x: 0, y: 0, heading: Math.PI / 2 },
    steps: [
      { type: 'line', x: 0, y: 36 },
      { type: 'bezier', x: 24, y: 36, control1: { x: 0, y: 44 }, control2: { x: 24, y: 44 },
        headingMode: 'linear', endHeading: Math.PI, timing: {mode: 'duration', seconds: 5} },
      { type: 'bezier', x: 24, y: 12, control1: { x: 24, y: 28 }, control2: { x: 24, y: 20 }, headingMode: 'constant', timing: {mode: 'speed', speed: 6} },
      { type: 'bezier', x: 0, y: 0, control1: { x: 24, y: 4 }, control2: { x: 8, y: 0 }, headingMode: 'tangent' },
    ],
  };
  const project = withPedroAssumptions(acknowledgeCalibration(base, 'assumed'));
  Object.assign(project.pedroCalibration!, {
    maxForwardVelocity: 48, maxStrafeVelocity: 42, forwardDeceleration: 28, strafeDeceleration: 36,
    forwardP: .32, forwardSecondaryP: .12, strafeP: .58, strafeSecondaryP: .18,
    coastFeedforward: .027, brakeFeedforward: .019, coastP: 0, headingP: 1000,
    forwardLinearBrake: .014, strafeLinearBrake: -.006, forwardQuadraticBrake: .004,
    strafeQuadraticBrake: .005, headingLinearBrake: .09, headingQuadraticBrake: -.007,
  });
  return project;
}

// Two menu programs for the same installed hardware. They also exercise titles
// that need filename conversion without sharing the full setup's default route.
export function createProgramFixtures(): Project[] {
  const straight = createSdkFixture();
  straight.name = 'Blue Hive';
  straight.routine = {
    start: {x: 2, y: 3, heading: 0},
    steps: [{type: 'line', x: 22, y: 3, timing: {mode: 'speed', speed: 11}}],
  };
  const cycle = createSdkFixture();
  cycle.name = '4PointCycle';
  cycle.routine = {
    start: {x: -4, y: 1, heading: 0},
    steps: [
      {type: 'line', x: 6, y: 1, timing: {mode: 'speed', speed: 7}},
      {type: 'bezier', x: 14, y: 11, control1: {x: 11, y: 1}, control2: {x: 14, y: 5},
        headingMode: 'linear', endHeading: Math.PI / 2, timing: {mode: 'duration', seconds: 4},
        markers: [{id: 'collect', deviceId: 'device-1', command: 'power', value: .4, progress: .45}]},
      {type: 'line', x: 14, y: 5},
      {type: 'wait', seconds: .45},
      {type: 'device', deviceId: 'device-1', command: 'stop'},
      {type: 'turn', angle: Math.PI / 4},
      {type: 'line', x: 18, y: 5},
    ],
  };
  return [straight, cycle];
}

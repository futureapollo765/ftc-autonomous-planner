import assert from 'node:assert/strict'
import test from 'node:test'
import type { Point, TrackingPod } from '../project/schema.ts'
import {
  solveTrackingWheelMotion, trackingWheelCondition, trackingWheelInPerTick, trackingWheelModel,
  trackingWheelOffset, TRACKING_WHEEL_MIN_CONDITION,
} from './index.ts'

const near = (actual: number, expected: number) => assert.ok(Math.abs(actual - expected) < 1e-9, `${actual} ≠ ${expected}`)

test('cardinal wheels export exact axes for profile matching and tilted wheels keep their full orientation', () => {
  const pods = [pod('sensorA', 2, 1.25, 0), pod('sensorB', 3.5, 1, Math.PI / 2)];
  const origin = { x: 0, y: 0 };
  const axes = trackingWheelModel(pods, origin).map(({cos,sin,signedOffset}) => [cos,sin,signedOffset]);
  assert.deepEqual(axes, [[1,0,-1.25], [0,1,3.5]]);
  pods[1].rollingDirection += Number.EPSILON;
  assert.equal(trackingWheelModel(pods, origin)[1].cos, Math.cos(pods[1].rollingDirection));
});

function pod(name: string, x: number, y: number, angle: number, direction: 1 | -1 = 1): TrackingPod {
  return { name, x, y, rollingDirection: angle, direction, diameter: 2, countsPerRevolution: 8192, signedOffset: 999 }
}

function ticksForMotion(pods: TrackingPod[], origin: Point, translation: Point, rotation: number): number[] {
  return pods.map(wheel => {
    // Independent rigid-body measurement equation at each wheel position.
    const x = wheel.x - origin.x
    const y = wheel.y - origin.y
    const alongX = translation.x - y * rotation
    const alongY = translation.y + x * rotation
    const distance = alongX * Math.cos(wheel.rollingDirection) + alongY * Math.sin(wheel.rollingDirection)
    return distance * wheel.countsPerRevolution! / (Math.PI * wheel.diameter) * wheel.direction
  })
}

test('two off-center wheels recover translation and remove pure rotational travel', () => {
  const origin = { x: 2, y: -3 }
  const pods = [pod('forward', 0, 4, 0), pod('left', -5, 0, Math.PI / 2, -1)]
  near(trackingWheelOffset(pods[0], origin), -7)
  near(trackingWheelOffset(pods[1], origin), -7)
  for (const motion of [
    { x: 12, y: -6, yaw: 0 }, { x: 0, y: 0, yaw: Math.PI / 2 }, { x: 8, y: -2, yaw: -0.4 },
  ]) {
    const actual = solveTrackingWheelMotion(pods, origin, ticksForMotion(pods, origin, motion, motion.yaw), motion.yaw)
    near(actual.x, motion.x)
    near(actual.y, motion.y)
  }
})

test('arbitrary orientations, unequal scales, reversed encoders and extra wheels solve the same body motion', () => {
  const origin = { x: -1.5, y: 2 }
  const pods = [
    pod('angledA', 5, -4, Math.PI / 6, -1), pod('angledB', -2, 6, Math.PI * 0.7),
    pod('third', 1, 3, Math.PI / 2, -1),
  ]
  pods[0].countsPerRevolution = 2000
  pods[1].diameter = 1.38
  pods[2].countsPerRevolution = 4096
  const translation = { x: 17, y: -8.5 }
  const angularIncrement = 0.27
  const actual = solveTrackingWheelMotion(pods, origin,
    ticksForMotion(pods, origin, translation, angularIncrement), angularIncrement)
  near(actual.x, translation.x)
  near(actual.y, translation.y)
  const model = trackingWheelModel(pods, origin)
  near(model[0].x, 6.5)
  near(model[0].y, -6)
  near(model[0].inPerTick, 2 * Math.PI / 2000)
  near(model[0].signedOffset, trackingWheelOffset(pods[0], origin))
  assert.notEqual(model[0].signedOffset, pods[0].signedOffset)
})

test('tracking solve rejects unobservable or unknown geometry and invalid observations', () => {
  const origin = { x: 0, y: 0 }
  const parallel = [pod('a', 0, 4, 0), pod('b', -5, 0, Math.PI)]
  assert.ok(trackingWheelCondition(parallel) < TRACKING_WHEEL_MIN_CONDITION)
  assert.throws(() => trackingWheelModel(parallel, origin), /different rolling directions/)
  parallel[1].rollingDirection = 0.001
  assert.throws(() => trackingWheelModel(parallel, origin), /different rolling directions/)
  parallel[1].rollingDirection = Math.PI / 2
  near(trackingWheelCondition(parallel), 0.25)
  parallel[1].countsPerRevolution = null
  assert.equal(trackingWheelInPerTick(parallel[1]), null)
  assert.throws(() => trackingWheelModel(parallel, origin), /counts per wheel revolution/)
  parallel[1].countsPerRevolution = 8192
  assert.throws(() => solveTrackingWheelMotion(parallel, origin, [1], 0), /one finite tick change/)
  assert.throws(() => solveTrackingWheelMotion(parallel, origin, [1, 2], NaN), /finite IMU/)
  assert.throws(() => solveTrackingWheelMotion(parallel, origin, [Infinity, 2], 0), /finite tick/)
})

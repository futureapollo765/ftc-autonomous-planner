import assert from 'node:assert/strict'
import test from 'node:test'
import { exampleProject, WHEEL_ROLES } from '../project/index.ts'
import {
  bodyToField, bodyToSdk, correctedDriveEncoder, displayAngle, displayDistance, fieldToBody, fieldToScreen,
  footprint, headingDelta, idealWheelSigns, physicalDriveDimensions, plannerToRoadRunner, screenToField, sdkToBody,
  sdkYawDelta, storedAngle, storedDistance, trackingWheelOffset,
} from './index.ts'

function almost(actual: number, expected: number) {
  assert.ok(Math.abs(actual - expected) < 1e-9, `Expected ${actual} ≈ ${expected}`)
}

test('FTC project units round-trip through display units without wrapping full turns', () => {
  almost(displayDistance(1, 'mm'), 25.4)
  almost(storedDistance(displayDistance(14.5, 'mm'), 'mm'), 14.5)
  almost(displayAngle(5 * Math.PI, 'deg'), 900)
  almost(storedAngle(displayAngle(-5 * Math.PI, 'deg'), 'deg'), -5 * Math.PI)
})

test('mounted SDK yaw crosses ±π using a short positive counterclockwise increment', () => {
  const before = storedAngle(179, 'deg')
  const after = storedAngle(-179, 'deg')
  almost(displayAngle(headingDelta(before, after), 'deg'), 2)
  almost(sdkYawDelta(before, after), headingDelta(before, after))
})

test('body, field, SDK, backend, and screen axes use the documented signs', () => {
  const pose = { x: 10, y: 20, heading: Math.PI / 2 }
  const body = { x: 4, y: 3 }
  const field = bodyToField(body, pose)
  almost(field.x, 7)
  almost(field.y, 24)
  const backInBody = fieldToBody(field, pose)
  almost(backInBody.x, body.x)
  almost(backInBody.y, body.y)
  const outward = { ...body, z: 2 }
  assert.deepEqual(bodyToSdk(outward), { x: -3, y: 4, z: 2 })
  assert.deepEqual(sdkToBody(bodyToSdk(outward)), outward)
  assert.deepEqual(plannerToRoadRunner(pose), pose)
  const viewport = { center: { x: 50, y: 60 }, pixelsPerInch: 2 }
  assert.deepEqual(fieldToScreen({ x: 7, y: 24 }, viewport), { x: 64, y: 12 })
  assert.deepEqual(screenToField({ x: 64, y: 12 }, viewport), { x: 7, y: 24 })
})

test('chassis footprint uses the configured pose origin and pod offsets are signed about that origin', () => {
  const { geometry } = exampleProject().robot
  const shifted = { ...geometry, poseOrigin: { x: 2, y: 1 } }
  const corner = footprint(shifted, { x: 2, y: 1, heading: 0 })[0]
  assert.deepEqual(corner, { x: 8.5, y: 8 })
  assert.deepEqual(physicalDriveDimensions(geometry), { wheelbase: 13, trackWidth: 14, center: { x: 0, y: 0 } })
  almost(trackingWheelOffset({ x: 1, y: 4, rollingDirection: 0 }, { x: 2, y: 1 }), -3)
  almost(trackingWheelOffset({ x: 1, y: 4, rollingDirection: Math.PI / 2 }, { x: 2, y: 1 }), -1)
})

test('ideal mecanum forward, left strafe, and counterclockwise turn signs mirror Road Runner', () => {
  const project = exampleProject()
  const pattern = (motion: Parameters<typeof idealWheelSigns>[1]) => {
    const signs = idealWheelSigns(project, motion)
    return WHEEL_ROLES.map(role => signs[role].wheel)
  }
  assert.deepEqual(pattern('forward'), [1, 1, 1, 1])
  assert.deepEqual(pattern('strafe-left'), [-1, 1, 1, -1])
  assert.deepEqual(pattern('turn-counterclockwise'), [-1, 1, -1, 1])
})

test('Road Runner removes SDK motor direction before applying independent encoder direction exactly once', () => {
  const project = exampleProject()
  for (const motor of [1, -1] as const) {
    for (const encoder of [1, -1] as const) {
      project.robot.drive.motors.frontLeft.direction = motor
      project.robot.drive.motors.frontLeft.encoder.direction = encoder
      const stages = idealWheelSigns(project, 'strafe-left').frontLeft
      assert.equal(stages.motor, stages.wheel * motor)
      assert.equal(stages.rawEncoder, stages.wheel * encoder)
      assert.equal(stages.sdkEncoder, stages.rawEncoder * motor)
      assert.equal(correctedDriveEncoder(stages.sdkEncoder * 100, motor, encoder), -100)
      assert.equal(stages.encoder, -1)
    }
  }
})

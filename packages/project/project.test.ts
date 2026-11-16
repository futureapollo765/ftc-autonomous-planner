import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import test from 'node:test'
import {
  acknowledgeCalibration, calibrationStatus, configurationHash, exampleProject, parseProject, projectHash,
  serializeProject, validateProject,
} from './index.ts'

const errors = (project: unknown, purpose?: Parameters<typeof validateProject>[1]) =>
  validateProject(project, purpose).filter(issue => issue.severity === 'error').map(issue => issue.path)

test('example file stays canonical and save/load preserves full-turn intent and unknown values', () => {
  const storedExample = readFileSync(new URL('../../examples/mecanum.ftcplan.json', import.meta.url), 'utf8')
  assert.equal(storedExample, serializeProject(exampleProject()))
  const project = parseProject(storedExample)
  project.routine.steps.splice(1, 1, { type: 'turn', angle: 9 * Math.PI })
  project.calibration.kS = null
  const saved = serializeProject(project)
  const reloaded = parseProject(saved)
  assert.deepEqual(reloaded.routine.steps[1], { type: 'turn', angle: 9 * Math.PI })
  assert.equal(reloaded.calibration.kS, null)
  assert.equal(serializeProject(reloaded), saved)
  assert.equal(projectHash(reloaded), projectHash(project))
})

test('hashes are deterministic across object insertion order and scoped to the right revisions', () => {
  const project = exampleProject()
  const reversed = Object.fromEntries(Object.entries(project).reverse())
  assert.equal(projectHash(parseProject(JSON.stringify(reversed))), projectHash(project))
  const configuration = configurationHash(project)
  const full = projectHash(project)
  project.routine.steps.push({ type: 'wait', seconds: 1 })
  assert.notEqual(projectHash(project), full)
  assert.equal(configurationHash(project), configuration)
  project.robot.imu.name = 'another_imu'
  assert.notEqual(configurationHash(project), configuration)
})

test('invalid editable states persist and invalid file shapes fail with a path', () => {
  const project = exampleProject()
  project.robot.geometry.length = -10
  assert.equal(parseProject(serializeProject(project)).robot.geometry.length, -10)
  assert.ok(errors(project).includes('robot.geometry.length'))
  assert.throws(() => parseProject('{"schemaVersion":2}'), /schemaVersion/)
  assert.throws(() => parseProject('broken:json'), /project/)
  assert.throws(() => parseProject(JSON.stringify({ ...project, extra: true })), /extra/)
})

test('preview and export require the appropriate known calibration values', () => {
  const project = exampleProject()
  assert.deepEqual(errors(project, 'export'), [])
  project.calibration.kA = null
  assert.deepEqual(errors(project, 'preview'), [])
  assert.ok(errors(project, 'export').includes('calibration.kA'))
  project.calibration.lateralInPerTick = null
  assert.ok(errors(project, 'preview').includes('calibration.lateralInPerTick'))
  project.calibration.lateralInPerTick = Number.MIN_VALUE
  project.calibration.inPerTick = 1000
  assert.ok(errors(project, 'preview').includes('calibration.lateralInPerTick'))
})

test('geometry and runtime wiring make calibration stale while route, display, and wiring notes do not', () => {
  const project = exampleProject()
  assert.equal(calibrationStatus(project), 'assumed')
  project.routine.start.x += 4
  project.ui.angleUnit = 'rad'
  project.robot.drive.motors.frontLeft.hub = 'Expansion Hub'
  assert.equal(calibrationStatus(project), 'assumed')
  project.robot.geometry.length = 18
  assert.equal(calibrationStatus(project), 'stale')
  assert.deepEqual(errors(project, 'preview'), [])
  assert.ok(errors(project, 'export').includes('calibration.basis'))
  const acknowledged = acknowledgeCalibration(project, 'measured')
  assert.equal(calibrationStatus(acknowledged), 'measured')
  assert.deepEqual(errors(acknowledged, 'export'), [])
  acknowledged.robot.drive.motors.frontLeft.encoder.direction = 1
  assert.equal(calibrationStatus(acknowledged), 'stale')
})

test('robot bindings and unsupported executable geometry produce actionable issues', () => {
  const project = exampleProject()
  project.robot.imu.usbFacing = 'DOWN'
  project.robot.drive.motors.frontLeft.name = project.robot.drive.motors.backLeft.name
  project.robot.geometry.wheels.backRight.roller = 'negative'
  project.robot.geometry.poseOrigin.x = 2
  project.robot.localization.type = 'two-pod'
  const paths = errors(project, 'export')
  for (const path of [
    'robot.drive.motors.backLeft.name', 'robot.imu.usbFacing', 'robot.geometry.wheels.backRight.roller',
    'robot.geometry.poseOrigin', 'robot.localization.pods.0.countsPerRevolution',
  ]) assert.ok(paths.includes(path), path)
})

test('degenerate line, zero turn, and negative wait report routine positions', () => {
  const project = exampleProject()
  project.routine.steps = [
    { type: 'line', x: project.routine.start.x, y: project.routine.start.y },
    { type: 'turn', angle: 0 },
    { type: 'wait', seconds: -1 },
  ]
  assert.deepEqual(errors(project, 'preview'), ['routine.steps.0', 'routine.steps.1.angle', 'routine.steps.2.seconds'])
})


test('tracking wheel offsets are derived automatically for legacy files and all hash boundaries', () => {
  const project = exampleProject()
  project.robot.localization.pods[0].x = 5
  project.robot.localization.pods[0].y = -4
  project.robot.localization.pods[0].rollingDirection = Math.PI / 2
  project.robot.localization.pods[0].signedOffset = -999
  const reloaded = parseProject(serializeProject(project))
  assert.ok(Math.abs(reloaded.robot.localization.pods[0].signedOffset - 5) < 1e-12)
  assert.equal(projectHash(reloaded), projectHash(project))
  assert.equal(configurationHash(reloaded), configurationHash(project))
  const legacy = JSON.parse(serializeProject(project))
  delete legacy.robot.localization.pods[0].signedOffset
  assert.deepEqual(parseProject(JSON.stringify(legacy)), reloaded)
  assert.equal(project.robot.localization.pods[0].signedOffset, -999)
})

test('tracking localization validates scales, directions, names and legacy two-pod count', () => {
  const project = exampleProject()
  project.robot.localization.type = 'tracking-wheels'
  for (const pod of project.robot.localization.pods) pod.countsPerRevolution = 8192
  let active = acknowledgeCalibration(project, 'assumed')
  assert.deepEqual(errors(active, 'export'), [])
  active.robot.localization.pods[0].name = active.robot.drive.motors.frontLeft.name
  active = acknowledgeCalibration(active, 'assumed')
  assert.deepEqual(errors(active, 'export'), [])
  active.robot.localization.pods[1].name = active.robot.localization.pods[0].name
  assert.ok(errors(active, 'export').includes('robot.localization.pods.1.name'))
  active.robot.localization.pods[1].name = 'imu'
  assert.ok(errors(active, 'export').includes('robot.localization.pods.1.name'))
  active.robot.localization.pods[1].name = 'lateral'
  active.robot.localization.pods[1].rollingDirection = 0.001
  assert.ok(errors(active, 'export').includes('robot.localization.pods'))
  active.robot.localization.pods[1].rollingDirection = Math.PI / 2
  active.robot.localization.pods[0].countsPerRevolution = null
  assert.ok(errors(active, 'export').includes('robot.localization.pods.0.countsPerRevolution'))
  active.robot.localization.pods[0].countsPerRevolution = 8192
  active.robot.localization.pods.push({ ...active.robot.localization.pods[0], name: 'third' })
  active = acknowledgeCalibration(active, 'assumed')
  assert.deepEqual(errors(active, 'export'), [])
  active.robot.localization.type = 'two-pod'
  assert.ok(errors(active, 'export').includes('robot.localization.pods'))
  active.robot.localization.pods.pop()
  active = acknowledgeCalibration(active, 'assumed')
  assert.deepEqual(errors(active, 'export'), [])
})

test('active tracking geometry invalidates calibration while a cached offset has no independent authority', () => {
  const project = exampleProject()
  project.robot.localization.type = 'tracking-wheels'
  for (const pod of project.robot.localization.pods) pod.countsPerRevolution = 8192
  const active = acknowledgeCalibration(project, 'measured')
  active.robot.localization.pods[0].signedOffset = 12345
  assert.equal(calibrationStatus(active), 'measured')
  active.robot.localization.pods[0].y += 1
  assert.equal(calibrationStatus(active), 'stale')
  const acknowledged = acknowledgeCalibration(active, 'measured')
  acknowledged.robot.localization.pods[1].direction = -1
  assert.equal(calibrationStatus(acknowledged), 'stale')
  project.robot.localization.type = 'drive-encoders'
  const drive = acknowledgeCalibration(project, 'measured')
  drive.robot.localization.pods[0].y += 1
  assert.equal(calibrationStatus(drive), 'measured')
})

test('independent tracking scales do not require matching unused drive encoder counts', () => {
  const project = exampleProject()
  project.robot.drive.motors.frontLeft.encoder.countsPerMotorRev = 8192
  project.robot.drive.motors.frontRight.encoder.countsPerMotorRev = 2000
  assert.ok(errors(project, 'export').includes('robot.drive.motors'))
  project.robot.localization.type = 'tracking-wheels'
  project.robot.localization.pods[0].name = project.robot.drive.motors.frontLeft.name
  project.robot.localization.pods[0].countsPerRevolution = 8192
  project.robot.localization.pods[1].name = project.robot.drive.motors.frontRight.name
  project.robot.localization.pods[1].countsPerRevolution = 2000
  const tracking = acknowledgeCalibration(project, 'assumed')
  assert.deepEqual(errors(tracking, 'export'), [])
})

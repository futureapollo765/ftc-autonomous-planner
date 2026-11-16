import { sha256 } from '@noble/hashes/sha256'
import { bytesToHex } from '@noble/hashes/utils'
import {
  countsPerWheelRevolution, HUB_AXIS, physicalDriveDimensions, STANDARD_ROLLERS, trackingWheelOffset, trackingWheelInPerTick, trackingWheelCondition, TRACKING_WHEEL_MIN_CONDITION,
} from '../geometry/index.ts'
import {
  CALIBRATION_KEYS, KINEMATICS_KEYS, projectSchema, WHEEL_ROLES,
} from './schema.ts'
import type { Calibration, Point, Project } from './schema.ts'

export * from './schema.ts'

export interface Issue {
  path: string
  severity: 'error' | 'warning'
  message: string
}

export type ValidationPurpose = 'project' | 'preview' | 'export'
export type CalibrationStatus = Calibration['provenance'] | 'stale'

type ShapeIssue = { path: (string | number)[]; message: string }

function structuralIssues(issues: ShapeIssue[]): Issue[] {
  return issues.map(issue => ({
    path: issue.path.join('.') || 'project',
    severity: 'error',
    message: issue.message,
  }))
}

export class ProjectFormatError extends Error {
  constructor(readonly issues: Issue[]) {
    super(issues.map(issue => `${issue.path}: ${issue.message}`).join('\n'))
    this.name = 'ProjectFormatError'
  }
}

export function parseProject(source: string): Project {
  let input: unknown
  try {
    input = JSON.parse(source)
  } catch (error) {
    const detail = error instanceof Error ? error.message : 'Unrecognized JSON.'
    throw new ProjectFormatError([{ path: 'project', severity: 'error', message: detail }])
  }
  const parsed = projectSchema.safeParse(input)
  if (!parsed.success) throw new ProjectFormatError(structuralIssues(parsed.error.issues))
  return normalizeTrackingWheelOffsets(parsed.data)
}

// signedOffset is a derived legacy cache. Recompute it at every persistence/hash boundary
// so edits from the CLI, imported files, and the inspector all use the same geometry.
export function normalizeTrackingWheelOffsets(project: Project): Project {
  const pods = project.robot.localization.pods.map(pod => {
    const signedOffset = trackingWheelOffset(pod, project.robot.geometry.poseOrigin)
    // Preserve a serializable editable state when extreme finite inputs overflow the formula.
    return { ...pod, signedOffset: Number.isFinite(signedOffset) ? signedOffset : pod.signedOffset }
  })
  return { ...project, robot: { ...project.robot, localization: { ...project.robot.localization, pods } } }
}

function ordered(value: unknown): unknown {
  if (Array.isArray(value)) return value.map(ordered)
  if (value === null || typeof value !== 'object') return value

  const record = value as Record<string, unknown>
  return Object.fromEntries(Object.keys(record).sort().map(key => [key, ordered(record[key])]))
}

export function canonicalJson(value: unknown, indentation?: number): string {
  return JSON.stringify(ordered(value), undefined, indentation)
}

export function serializeProject(project: Project): string {
  return canonicalJson(normalizeTrackingWheelOffsets(projectSchema.parse(project)), 2) + '\n'
}

function hash(value: unknown): string {
  return bytesToHex(sha256(canonicalJson(value)))
}

export function projectHash(project: Project): string {
  return hash(normalizeTrackingWheelOffsets(project))
}

export function configurationHash(project: Project): string {
  const { robot, calibration, limits, exportTarget } = normalizeTrackingWheelOffsets(project)
  return hash({ robot, calibration, limits, exportTarget })
}

export function calibrationBasis(project: Project): string {
  const { drive, geometry, imu, localization } = normalizeTrackingWheelOffsets(project).robot
  const motors = Object.fromEntries(WHEEL_ROLES.map(role => {
    const { name, direction, encoder } = drive.motors[role]
    return [role, { name, direction, encoder }]
  }))
  const activeLocalization = localization.type === 'drive-encoders' ? { type: localization.type } : localization
  return hash({ geometry, imu, drive: { type: drive.type, motors }, localization: activeLocalization })
}

export function calibrationStatus(project: Project): CalibrationStatus {
  const { basis, provenance } = project.calibration
  if (provenance === 'unknown') return 'unknown'
  return basis === calibrationBasis(project) ? provenance : 'stale'
}

export function acknowledgeCalibration(project: Project, provenance: 'assumed' | 'measured'): Project {
  return { ...project, calibration: { ...project.calibration, provenance, basis: calibrationBasis(project) } }
}

const placementTolerance = 1e-6
const deviceName = (name: string) => name.length > 0 && name === name.trim() && !/[\x00-\x1F\x7F]/u.test(name)

export function validateProject(input: unknown, purpose: ValidationPurpose = 'project'): Issue[] {
  const parsed = projectSchema.safeParse(input)
  if (!parsed.success) return structuralIssues(parsed.error.issues)
  const project = parsed.data
  const issues: Issue[] = []
  const add = (path: string, message: string, severity: Issue['severity'] = 'error') =>
    issues.push({ path, message, severity })
  const positive = (path: string, value: number) => {
    if (value <= 0) add(path, 'Enter a value greater than zero.')
  }
  const compatible = (path: string, message: string) =>
    add(path, message, purpose === 'project' ? 'warning' : 'error')

  if (!project.name.trim()) add('name', 'Enter a project name.')

  const { geometry, imu, drive, localization } = project.robot
  positive('robot.geometry.length', geometry.length)
  positive('robot.geometry.width', geometry.width)
  const { wheelbase, trackWidth, center } = physicalDriveDimensions(geometry)
  const { frontLeft, frontRight, backLeft, backRight } = geometry.wheels
  if (wheelbase <= 0 || trackWidth <= 0) {
    add('robot.geometry.wheels', 'Place front wheels ahead of rear wheels and left wheels left of right wheels.')
  }
  if (Math.abs(geometry.poseOrigin.x) > geometry.length / 2 || Math.abs(geometry.poseOrigin.y) > geometry.width / 2) {
    add('robot.geometry.poseOrigin', 'Place the pose origin inside the chassis footprint.')
  }
  if (Math.hypot(geometry.poseOrigin.x - center.x, geometry.poseOrigin.y - center.y) > placementTolerance) {
    compatible('robot.geometry.poseOrigin', 'Road Runner mecanum requires the pose origin at the center of the four wheel positions.')
  }
  const edgeMisalignment = [
    frontLeft.x - frontRight.x, backLeft.x - backRight.x, frontLeft.y - backLeft.y, frontRight.y - backRight.y,
  ]
  if (edgeMisalignment.some(offset => Math.abs(offset) > placementTolerance)) {
    compatible('robot.geometry.wheels', 'Place the wheel centers at the four corners of a rectangle aligned with the chassis axes for Road Runner mecanum.')
  }

  const names = new Set<string>()
  const nameBinding = (path: string, name: string) => {
    if (!deviceName(name)) add(path, 'Enter the exact nonblank Robot Controller hardware-map name.')
    else if (names.has(name)) add(path, `Hardware-map name "${name}" is already assigned.`)
    else names.add(name)
  }

  const knownEncoderScales: number[] = []
  const wiring = new Set<string>()
  for (const role of WHEEL_ROLES) {
    const wheel = geometry.wheels[role]
    const motor = drive.motors[role]
    const wheelPath = `robot.geometry.wheels.${role}`
    const motorPath = `robot.drive.motors.${role}`
    positive(`${wheelPath}.diameter`, wheel.diameter)
    if (Math.abs(wheel.diameter - frontLeft.diameter) > placementTolerance) {
      compatible(`${wheelPath}.diameter`, 'Road Runner mecanum uses four wheels of the same diameter.')
    }
    if (wheel.roller !== STANDARD_ROLLERS[role]) {
      compatible(`${wheelPath}.roller`, `Use the ${STANDARD_ROLLERS[role]} axle slope at this corner for the supported mecanum roller pattern.`)
    }
    nameBinding(`${motorPath}.name`, motor.name)
    if (motor.port !== undefined && (!Number.isInteger(motor.port) || motor.port < 0 || motor.port > 3)) {
      add(`${motorPath}.port`, 'Enter a REV motor port number from 0 to 3.')
    }
    if (motor.hub?.trim() && motor.port !== undefined) {
      const address = JSON.stringify([motor.hub.trim(), motor.port])
      if (wiring.has(address)) add(`${motorPath}.port`, 'This hub and port are already listed in the wiring notes.', 'warning')
      wiring.add(address)
    }
    const { countsPerMotorRev, motorRevolutionsPerWheelRevolution } = motor.encoder
    if (countsPerMotorRev !== null) positive(`${motorPath}.encoder.countsPerMotorRev`, countsPerMotorRev)
    if (motorRevolutionsPerWheelRevolution !== null) {
      positive(`${motorPath}.encoder.motorRevolutionsPerWheelRevolution`, motorRevolutionsPerWheelRevolution)
    }
    const counts = countsPerWheelRevolution(motor.encoder)
    if (counts !== null && !Number.isFinite(counts)) {
      add(`${motorPath}.encoder`, 'Enter values that give a finite count per wheel revolution.')
    } else if (counts !== null) knownEncoderScales.push(counts)
  }
  if (localization.type === 'drive-encoders'
    && knownEncoderScales.some(counts => Math.abs(counts - knownEncoderScales[0]) > placementTolerance)) {
    compatible('robot.drive.motors', 'Use the same decoded encoder counts per wheel revolution at every corner for the shared in/tick scale.')
  }

  nameBinding('robot.imu.name', imu.name)
  if (HUB_AXIS[imu.logoFacing] === HUB_AXIS[imu.usbFacing]) {
    add('robot.imu.usbFacing', 'Choose a direction perpendicular to the logo-facing direction.')
  }

  const trackingActive = localization.type !== 'drive-encoders'
  const podSeverity = trackingActive ? 'error' : 'warning'
  if (localization.type === 'two-pod' && localization.pods.length !== 2) {
    add('robot.localization.pods', 'The two-pod mode requires exactly two tracking wheels. Choose tracking wheels and IMU for more wheels.')
  }
  if (trackingActive) {
    const condition = trackingWheelCondition(localization.pods)
    if (!Number.isFinite(condition) || condition < TRACKING_WHEEL_MIN_CONDITION) {
      add('robot.localization.pods', 'Add at least two wheels with sufficiently different rolling directions. Parallel or nearly parallel wheels cannot determine both translation axes.')
    }
  }
  const podNames = new Set<string>([imu.name])
  localization.pods.forEach((pod, i) => {
    const path = `robot.localization.pods.${i}`
    if (!deviceName(pod.name)) add(`${path}.name`, 'Enter the tracking encoder hardware-map name.', podSeverity)
    else if (podNames.has(pod.name)) add(`${path}.name`, 'Use a unique name for each tracking encoder, different from the IMU name.', podSeverity)
    podNames.add(pod.name)
    if (pod.diameter <= 0) add(`${path}.diameter`, 'Enter a wheel diameter greater than zero.', podSeverity)
    if (pod.countsPerRevolution !== null && pod.countsPerRevolution <= 0) {
      add(`${path}.countsPerRevolution`, 'Enter positive decoded counts per wheel revolution, including gearing.', podSeverity)
    }
    if (trackingActive && trackingWheelInPerTick(pod) === null) {
      add(`${path}.countsPerRevolution`, 'Enter wheel diameter and decoded counts per wheel revolution that give a finite positive inches-per-tick scale.')
    }
    const x = pod.x - geometry.poseOrigin.x
    const y = pod.y - geometry.poseOrigin.y
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(trackingWheelOffset(pod, geometry.poseOrigin))) {
      add(`${path}.signedOffset`, 'Enter wheel offsets that give a finite rotational compensation distance.', podSeverity)
    }
  })

  const { limits, field, routine, calibration } = project
  positive('limits.maxWheelVel', limits.maxWheelVel)
  positive('limits.maxProfileAccel', limits.maxProfileAccel)
  positive('limits.maxAngVel', limits.maxAngVel)
  positive('limits.maxAngAccel', limits.maxAngAccel)
  if (limits.minProfileAccel >= 0) add('limits.minProfileAccel', 'Enter a negative deceleration bound.')

  positive('field.width', field.width)
  positive('field.height', field.height)
  positive('field.grid', field.grid)

  const status = calibrationStatus(project)
  if (status === 'unknown') {
    add('calibration.provenance', 'Record the calibration as assumed or measured when the values are available.',
      purpose === 'export' ? 'error' : 'warning')
  } else if (status === 'stale') {
    add('calibration.basis', 'Review calibration after the geometry or hardware change, then record its provenance again.',
      purpose === 'export' ? 'error' : 'warning')
  } else if (status === 'assumed') {
    add('calibration.provenance', 'Calibration values are assumptions for software preview and build verification.', 'warning')
  }
  const neededKeys: readonly (keyof Calibration)[] = purpose === 'export'
    ? CALIBRATION_KEYS : purpose === 'preview' ? KINEMATICS_KEYS : []
  for (const key of CALIBRATION_KEYS) {
    const value = calibration[key]
    const path = `calibration.${key}`
    if (value === null) {
      if (neededKeys.includes(key)) add(path, 'Enter a calibration value for this operation.')
      continue
    }
    if ((KINEMATICS_KEYS as readonly string[]).includes(key) || key === 'kV') positive(path, value)
    else if (value < 0) add(path, 'Enter a nonnegative calibration value.')
  }
  const { inPerTick, lateralInPerTick } = calibration
  if (inPerTick !== null && inPerTick > 0 && lateralInPerTick !== null && lateralInPerTick > 0) {
    const lateralMultiplier = inPerTick / lateralInPerTick
    if (!Number.isFinite(lateralMultiplier) || lateralMultiplier <= 0) {
      add('calibration.lateralInPerTick', 'Enter scales that produce a finite positive forward-to-lateral scale ratio.')
    }
  }

  const withinField = (point: Point, path: string) => {
    if (field.width > 0 && field.height > 0
      && (Math.abs(point.x) > field.width / 2 || Math.abs(point.y) > field.height / 2)) {
      add(path, 'The pose origin is outside the configured field boundary.', 'warning')
    }
  }
  withinField(routine.start, 'routine.start')
  let position: Point = routine.start
  routine.steps.forEach((step, i) => {
    const path = `routine.steps.${i}`
    switch (step.type) {
      case 'line':
      case 'spline':
        if (Math.hypot(step.x - position.x, step.y - position.y) < placementTolerance) {
          add(path, 'Move this endpoint away from the preceding position.')
        }
        withinField(step, path)
        position = step
        break
      case 'turn':
        if (step.angle === 0) add(`${path}.angle`, 'Enter a nonzero turn angle or remove the step.')
        break
      case 'wait':
        positive(`${path}.seconds`, step.seconds)
        break
    }
  })
  return issues
}

export function exampleProject(): Project {
  const directions = { frontLeft: -1, frontRight: 1, backLeft: -1, backRight: 1 } as const
  const positions = {
    frontLeft: [6.5, 7],
    frontRight: [6.5, -7],
    backLeft: [-6.5, 7],
    backRight: [-6.5, -7],
  } as const
  const wheels = Object.fromEntries(WHEEL_ROLES.map(role => {
    const [x, y] = positions[role]
    return [role, { x, y, diameter: 3.78, roller: STANDARD_ROLLERS[role] }]
  }))
  const motors = Object.fromEntries(WHEEL_ROLES.map((role, port) => [role, {
    name: role,
    direction: directions[role],
    encoder: {
      source: 'motor',
      direction: directions[role],
      countsPerMotorRev: 28,
      motorRevolutionsPerWheelRevolution: 19.2,
    },
    hub: 'Control Hub',
    port,
  }]))
  const project = projectSchema.parse({
    schemaVersion: 1,
    name: 'Mecanum practice route',
    robot: {
      geometry: { length: 17, width: 16, poseOrigin: { x: 0, y: 0 }, wheels },
      drive: { type: 'mecanum', motors },
      imu: { name: 'imu', logoFacing: 'UP', usbFacing: 'FORWARD' },
      localization: {
        type: 'drive-encoders',
        pods: [
          { name: 'parallel', x: 0, y: 3, rollingDirection: 0, direction: 1, diameter: 1.38, countsPerRevolution: null, signedOffset: -3 },
          { name: 'perpendicular', x: -3, y: 0, rollingDirection: Math.PI / 2, direction: 1, diameter: 1.38, countsPerRevolution: null, signedOffset: -3 },
        ],
      },
    },
    calibration: {
      provenance: 'assumed',
      basis: null,
      inPerTick: 0.022,
      lateralInPerTick: 0.018,
      effectiveTrackWidth: 14.5,
      kS: 0.25,
      kV: 0.18,
      kA: 0.023,
      axialGain: 2.0,
      lateralGain: 3.0,
      headingGain: 4.0,
      axialVelGain: 0,
      lateralVelGain: 0,
      headingVelGain: 0,
    },
    limits: { maxWheelVel: 30, minProfileAccel: -25, maxProfileAccel: 25, maxAngVel: Math.PI, maxAngAccel: Math.PI },
    field: { width: 144, height: 144, grid: 12 },
    routine: {
      start: { x: -48, y: -24, heading: 0 },
      steps: [
        { type: 'line', x: -12, y: -24 },
        { type: 'turn', angle: Math.PI / 2 },
        { type: 'wait', seconds: 0.75 },
        { type: 'line', x: -12, y: 18 },
      ],
    },
    exportTarget: 'roadrunner-1.0',
    ui: { distanceUnit: 'in', angleUnit: 'deg' },
  })
  return acknowledgeCalibration(project, 'assumed')
}

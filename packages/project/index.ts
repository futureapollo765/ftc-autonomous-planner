import { sha256 } from '@noble/hashes/sha256'
import { bytesToHex } from '@noble/hashes/utils'
import {
  countsPerWheelRevolution, HUB_AXIS, physicalDriveDimensions, STANDARD_ROLLERS, trackingWheelOffset, trackingWheelInPerTick, trackingWheelCondition, TRACKING_WHEEL_MIN_CONDITION,
} from '../geometry/index.ts'
import {
  CALIBRATION_KEYS, DEFAULT_PEDRO_RUNTIME, KINEMATICS_KEYS, PEDRO_CALIBRATION_KEYS, podHardwareName, projectSchema, WHEEL_ROLES,
} from './schema.ts'
import type { Calibration, PedroCalibration, Point, Project } from './schema.ts'
import { moveTravelLength, moveSpeedLimit } from './timing.ts'
import { pedroCurveControls } from '../geometry/markers.ts'
import { cubicStationaryParameter, pedroJoins, pedroJoinNotice } from '../geometry/curves.ts'
import { validateDevices } from './devices.ts'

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
  const { robot, calibration, pedroCalibration, limits, exportTarget } = normalizeTrackingWheelOffsets(project)
  const runtime = exportTarget === 'pedro-3.0' ? { pedroRuntime: pedroRuntimeSettings(project) } : {}
  return hash({ robot, calibration, ...(pedroCalibration ? {pedroCalibration} : {}), ...runtime, limits, exportTarget })
}

export function pedroRuntimeSettings(project: Project): typeof DEFAULT_PEDRO_RUNTIME {
  return { ...DEFAULT_PEDRO_RUNTIME, ...project.pedroRuntime }
}

export function pedroTranslationGain(tuning: PedroCalibration, axis: 'forward' | 'strafe', errorInches: number): number | null {
  const branch = Math.abs(errorInches) < 2.5 ? 'SecondaryP' : 'P'
  return tuning[`${axis}${branch}`]
}

export function calibrationBasis(project: Project): string {
  const { drive, geometry, imu, localization } = normalizeTrackingWheelOffsets(project).robot
  const motors = Object.fromEntries(WHEEL_ROLES.map(role => {
    const { name, direction, encoder } = drive.motors[role]
    return [role, { name, direction, encoder }]
  }))
  // Preserve physical calibration when only the display name of an encoder changes.
  const activeLocalization = localization.type === 'drive-encoders' ? { type: localization.type } : {
    ...localization, pods: localization.pods.map(pod => ({
      ...pod, name: podHardwareName(pod),
      encoderSource: pod.encoderSource && (pod.encoderSource.hub || pod.encoderSource.channel !== null)
        ? { hub: pod.encoderSource.hub, channel: pod.encoderSource.channel } : undefined,
    })),
  }
  // Keep the legacy cardinal basis stable. Arming, runtime policy and the
  // inactive orientation representation do not change the installed transform.
  const activeImu = imu.mountingMode === 'arbitrary'
    ? { name: imu.name, mountingMode: 'arbitrary', rotationDegrees: imu.rotationDegrees }
    : { name: imu.name, logoFacing: imu.logoFacing, usbFacing: imu.usbFacing }
  return hash({ geometry, imu: activeImu, drive: { type: drive.type, motors }, localization: activeLocalization })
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
  const issues: Issue[] = validateDevices(project)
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
    compatible('robot.geometry.poseOrigin', 'Mecanum localization requires the pose origin at the center of the four wheel positions.')
  }
  const edgeMisalignment = [
    frontLeft.x - frontRight.x, backLeft.x - backRight.x, frontLeft.y - backLeft.y, frontRight.y - backRight.y,
  ]
  if (edgeMisalignment.some(offset => Math.abs(offset) > placementTolerance)) {
    compatible('robot.geometry.wheels', 'Place the wheel centers at the four corners of a rectangle aligned with the chassis axes for the mecanum drivetrain.')
  }

  const names = new Set<string>()
  const nameBinding = (path: string, name: string) => {
    if (!deviceName(name)) add(path, 'Enter the exact nonblank Robot Controller hardware-map name.')
    else if (names.has(name)) add(path, `Hardware-map name "${name}" is already assigned.`)
    else names.add(name)
  }

  const knownEncoderScales: number[] = []
  const driveWiring = new Map<string, string>()
  for (const role of WHEEL_ROLES) {
    const wheel = geometry.wheels[role]
    const motor = drive.motors[role]
    const wheelPath = `robot.geometry.wheels.${role}`
    const motorPath = `robot.drive.motors.${role}`
    positive(`${wheelPath}.diameter`, wheel.diameter)
    if (Math.abs(wheel.diameter - frontLeft.diameter) > placementTolerance) {
      compatible(`${wheelPath}.diameter`, 'The mecanum drivetrain uses four wheels of the same diameter.')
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
      if (driveWiring.has(address)) add(`${motorPath}.port`, 'This hub and port are already listed in the wiring notes.', 'warning')
      driveWiring.set(address, motor.name)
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
  if (imu.mountingMode === 'arbitrary') {
    if (!imu.rotationDegrees) add('robot.imu.rotationDegrees', 'Enter the intrinsic Z, Y and X mounting angles in degrees.')
  } else if (HUB_AXIS[imu.logoFacing] === HUB_AXIS[imu.usbFacing]) {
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
  const podNames = new Set<string>()
  const sourceNames = new Set<string>([imu.name])
  const podChannels = new Set<string>()
  localization.pods.forEach((pod, i) => {
    const path = `robot.localization.pods.${i}`
    if (!deviceName(pod.name) || podNames.has(pod.name)) add(`${path}.name`, 'Give each tracking wheel a unique nonempty name.', podSeverity)
    podNames.add(pod.name)
    const sourceName = podHardwareName(pod)
    const sourcePath = pod.encoderSource?.hardwareName !== undefined ? `${path}.encoderSource.hardwareName` : `${path}.name`
    if (!deviceName(sourceName) || sourceNames.has(sourceName)) {
      add(sourcePath, 'Use a distinct configured encoder-channel name for each pod, different from the IMU.', podSeverity)
    }
    sourceNames.add(sourceName)
    if (pod.encoderSource && (pod.encoderSource.hub || pod.encoderSource.channel !== null || !pod.encoderSource.hardwareName)) {
      const { hub, channel } = pod.encoderSource
      if (!hub.trim()) add(`${path}.encoderSource.hub`, 'Enter the hub identity for this encoder channel.', podSeverity)
      if (channel === null || !Number.isInteger(channel) || channel < 0 || channel > 3) {
        add(`${path}.encoderSource.channel`, 'Enter a REV encoder channel from 0 to 3.', podSeverity)
      } else if (hub.trim()) {
        const address = JSON.stringify([hub.trim(), channel])
        if (podChannels.has(address)) add(`${path}.encoderSource.channel`, 'Each tracking wheel needs an independent encoder channel.', podSeverity)
        podChannels.add(address)
        const driveAtPort = driveWiring.get(address)
        if (driveAtPort && driveAtPort !== sourceName) {
          add(sourcePath, `The drive motor on this channel is configured as "${driveAtPort}". Use that name for its encoder or select another channel.`, podSeverity)
        } else {
          const driveSource = Object.values(drive.motors).find(motor => motor.name === sourceName)
          if (driveSource?.hub?.trim() && driveSource.hub.trim() !== hub.trim()) {
            add(`${path}.encoderSource.hub`, `The drive motor "${sourceName}" is wired to ${driveSource.hub}.`, podSeverity)
          }
          if (driveSource?.port !== undefined && driveSource.port !== channel) {
            add(`${path}.encoderSource.channel`, `The drive motor "${sourceName}" is wired to port ${driveSource.port}.`, podSeverity)
          }
        }
      }
    }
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

  const pedro = project.exportTarget === 'pedro-3.0'
  const usesDriveCalibration = !pedro || localization.type === 'drive-encoders'
  const status = calibrationStatus(project)
  if (usesDriveCalibration && status === 'unknown') {
    add('calibration.provenance', 'Record the calibration as assumed or measured when the values are available.',
      purpose === 'export' && !pedro ? 'error' : 'warning')
  } else if (usesDriveCalibration && status === 'stale') {
    add('calibration.basis', 'Review calibration after the geometry or hardware change, then record its provenance again.',
      purpose === 'export' && !pedro ? 'error' : 'warning')
  } else if (usesDriveCalibration && status === 'assumed') {
    add('calibration.provenance', 'Calibration values are assumptions for software preview and build verification.', 'warning')
  }
  const neededKeys: readonly (keyof Calibration)[] = pedro
    ? (purpose === 'export' && localization.type === 'drive-encoders' ? ['inPerTick','lateralInPerTick'] : [])
    : purpose === 'export' ? CALIBRATION_KEYS : purpose === 'preview' ? KINEMATICS_KEYS : []
  for (const key of CALIBRATION_KEYS) {
    if (pedro && (!usesDriveCalibration || !['inPerTick', 'lateralInPerTick'].includes(key))) continue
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
  if (usesDriveCalibration && inPerTick !== null && inPerTick > 0 && lateralInPerTick !== null && lateralInPerTick > 0) {
    const lateralMultiplier = inPerTick / lateralInPerTick
    if (!Number.isFinite(lateralMultiplier) || lateralMultiplier <= 0) {
      add('calibration.lateralInPerTick', 'Enter scales that produce a finite positive forward-to-lateral scale ratio.')
    }
  }

  if (field.layout === 'biobuzz-2026' && (field.width !== 144 || field.height !== 144)) {
    add('field', 'BIOBUZZ schematic uses a 144 by 144 inch field. Restore these dimensions or select the plain grid.')
  }
  if (pedro) {
    const tuning = project.pedroCalibration
    const runtime = pedroRuntimeSettings(project)
    if (!/^[a-z][a-z0-9-]{0,47}$/u.test(runtime.savedProfileId)) {
      add('pedroRuntime.savedProfileId', 'Use 1–48 lowercase letters, digits or hyphens, starting with a letter.')
    }
    if (!imu.orientationConfirmed) add('robot.imu.orientationConfirmed', 'Pedro autonomous requires physical IMU mounting confirmation before it can arm.', 'warning')
    if (runtime.maxDrivePower < 0 || runtime.maxDrivePower > 1) add('pedroRuntime.maxDrivePower', 'Enter a wheel power cap from 0 to 1.')
    if (runtime.maxPathSpeed <= 0 || runtime.maxPathSpeed > 1) add('pedroRuntime.maxPathSpeed', 'Enter a fraction of calibrated speed above zero and at most 1.')
    positive('pedroRuntime.headingKpLimit', runtime.headingKpLimit)
    const deadband = runtime.headingDeadbandDegrees
    if (deadband < 0 || deadband >= 180 || (tuning?.headingTolerance != null && deadband * Math.PI / 180 >= tuning.headingTolerance)) {
      add('pedroRuntime.headingDeadbandDegrees', 'Use a nonnegative deadband below 180° and smaller than the heading tolerance.')
    }
    positive('pedroRuntime.maxHeadingFeedback', runtime.maxHeadingFeedback)
    if (runtime.maxHeadingFeedback > 1) add('pedroRuntime.maxHeadingFeedback', 'Enter a maximum heading feedback at most 1.')
    positive('pedroRuntime.driveStartupPowerPerSecond', runtime.driveStartupPowerPerSecond)
    if (runtime.requireSavedCalibration && !runtime.useSavedCalibration) add('pedroRuntime.requireSavedCalibration', 'Enable saved profile loading to require a matching profile.')
    if (!tuning) {
      if (purpose === 'export') add('pedroCalibration', 'Enter Pedro calibration and record its provenance before export.')
    } else {
      const tuningStatus = pedroCalibrationStatus(project)
      if (tuningStatus === 'unknown' || tuningStatus === 'stale') {
        add('pedroCalibration', 'Review the Pedro tuning for this robot and record it as assumed or measured.', purpose === 'export' ? 'error' : 'warning')
      } else if (tuningStatus === 'assumed') add('pedroCalibration', 'Pedro tuning values are software examples and require physical measurement and tuning.', 'warning')
      for (const key of PEDRO_CALIBRATION_KEYS) {
        const value = tuning[key]
        if (value === null) { if (purpose === 'export') add(`pedroCalibration.${key}`, 'Enter a Pedro tuning value before export.'); continue }
        if (['maxForwardVelocity','maxStrafeVelocity','forwardDeceleration','strafeDeceleration','positionTolerance','headingTolerance','velocityTolerance','pathTimeoutSeconds','headingP','forwardP','strafeP','forwardSecondaryP','strafeSecondaryP'].includes(key)) positive(`pedroCalibration.${key}`, value)
        if (key === 'coastP' && value < 0) add('pedroCalibration.coastP', 'Enter a nonnegative manual coast feedback gain.')
      }
    }
    if (purpose === 'export' && localization.type === 'drive-encoders' && (status === 'stale' || status === 'unknown')) {
      add('calibration', 'Review and record the drive encoder scales before exporting this localizer.')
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
  let blockSeconds = 0
  let hasTimedMove = false
  const watchdog = pedro && routine.steps.some(step => 'timing' in step && step.timing)
    ? project.pedroCalibration?.pathTimeoutSeconds : null
  const joins = pedro ? pedroJoins(routine) : undefined
  routine.steps.forEach((step, i) => {
    const path = `routine.steps.${i}`
    const join = joins?.get(i)
    if (join) {
      const notice = pedroJoinNotice(join)
      if (notice) add(`routine.steps.${join.outgoingIndex}`, notice, 'warning')
    }
    switch (step.type) {
      case 'bezier':
        if (!pedro) compatible(path, 'Bezier control points require the Pedro backend.')
        if (step.headingMode === 'linear' && step.endHeading === undefined) add(`${path}.endHeading`, 'Enter the final heading for linear interpolation.')
        if (Math.hypot(step.control1.x - position.x, step.control1.y - position.y) < placementTolerance || Math.hypot(step.control2.x - step.x, step.control2.y - step.y) < placementTolerance) {
          add(path, 'Place curve handles away from their endpoints to define nonzero tangents.')
        }
        if (cubicStationaryParameter(position, step.control1, step.control2, step) !== undefined) {
          add(path, 'This curve has a stationary point or cusp. Adjust its handles so its travel tangent stays nonzero.')
        }
        withinField(step.control1, `${path}.control1`)
        withinField(step.control2, `${path}.control2`)
      case 'line':
      case 'spline':
        if (step.timing || watchdog) {
          const length = moveTravelLength(position, step, project.exportTarget)
          const setting = step.timing
          if (setting) {
            const key = setting.mode === 'speed' ? 'speed' : 'seconds'
            const value = setting.mode === 'speed' ? setting.speed : setting.seconds
            positive(`${path}.timing.${key}`, value)
            if (!Number.isFinite(length)) add(path, 'Path length exceeds the supported numeric range.')
            else if (value > 0) {
              const requested = setting.mode === 'speed' ? value : length / value
              if (requested > limits.maxWheelVel) {
                add(`${path}.timing.${key}`, 'This move requests more than the global speed limit. Its effective speed will be capped.', 'warning')
              }
              if (requested === 0 || !Number.isFinite(length / moveSpeedLimit(setting, length, limits.maxWheelVel))) {
                add(`${path}.timing.${key}`, 'The selected speed and travel distance cannot produce a finite positive travel time.')
              }
            }
          }
          if (watchdog) {
            hasTimedMove ||= Boolean(setting)
            blockSeconds += length / moveSpeedLimit(setting, length, limits.maxWheelVel)
            const next = routine.steps[i + 1]
            if (!next || !('x' in next) || joins?.get(i)?.reversal) {
              if (hasTimedMove && blockSeconds >= watchdog) {
                add(path, 'Nominal travel time reaches the motion block timeout. Increase the timeout or shorten the scheduled travel time.', 'warning')
              }
              hasTimedMove = false
              blockSeconds = 0
            }
          }
        }
        if (pedro && step.type === 'spline') {
          const [first, second] = pedroCurveControls(position, step)
          if (cubicStationaryParameter(position, first, second, step) !== undefined) {
            add(path, 'The converted Pedro curve has a stationary point or cusp. Adjust the spline tangents.')
          }
        }
        if (step.type !== 'bezier' && Math.hypot(step.x - position.x, step.y - position.y) < placementTolerance) {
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

export function pedroCalibrationStatus(project: Project): CalibrationStatus {
  const tuning = project.pedroCalibration
  if (!tuning || tuning.provenance === 'unknown' || PEDRO_CALIBRATION_KEYS.some(key => tuning[key] == null)) return 'unknown'
  return tuning.basis === calibrationBasis(project) ? tuning.provenance : 'stale'
}

export function withPedroAssumptions(project: Project): Project {
  const next: Project = { ...project, exportTarget: 'pedro-3.0', pedroCalibration: {
    provenance: 'assumed', basis: calibrationBasis(project),
    maxForwardVelocity: 40, maxStrafeVelocity: 35, forwardDeceleration: 30, strafeDeceleration: 25,
    headingP: 1.5, forwardP: 0.08, forwardSecondaryP: 0.08, strafeP: 0.08, strafeSecondaryP: 0.08,
    brakeFeedforward: 0.025, coastP: 0.02, coastFeedforward: 0.025,
    forwardLinearBrake: 0.05, strafeLinearBrake: 0.05, forwardQuadraticBrake: 1 / 60, strafeQuadraticBrake: 0.02,
    headingLinearBrake: 0.05, headingQuadraticBrake: 0.1,
    positionTolerance: 1, headingTolerance: 0.03, velocityTolerance: 1, pathTimeoutSeconds: 30,
  }}
  return next
}

export function pedroExampleProject(): Project {
  const project = withPedroAssumptions(exampleProject())
  project.name = 'BIOBUZZ Pedro route'
  project.field.layout = 'biobuzz-2026'
  project.routine = {
    start: {x: -48, y: -40, heading: 0},
    steps: [
      { type: 'bezier', x: 16, y: -40, control1: {x: -30, y: -40}, control2: {x: 0, y: -40}, headingMode: 'constant' },
      { type: 'bezier', x: 48, y: -8, control1: {x: 32, y: -40}, control2: {x: 48, y: -32}, headingMode: 'constant' },
      { type: 'wait', seconds: 1 },
    ],
  }
  return project
}

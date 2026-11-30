import { WHEEL_ROLES } from '../project/schema.ts'
import type {
  Direction, HubFacing, Point, Pose, Project, RobotGeometry, TrackingPod, WheelRole,
} from '../project/schema.ts'

export const MILLIMETERS_PER_INCH = 25.4
export const TAU = 2 * Math.PI

export function displayDistance(inches: number, unit: Project['ui']['distanceUnit']): number {
  return unit === 'mm' ? inches * MILLIMETERS_PER_INCH : inches
}

export function storedDistance(value: number, unit: Project['ui']['distanceUnit']): number {
  return unit === 'mm' ? value / MILLIMETERS_PER_INCH : value
}

export function displayAngle(radians: number, unit: Project['ui']['angleUnit']): number {
  return unit === 'deg' ? radians * 180 / Math.PI : radians
}

export function storedAngle(value: number, unit: Project['ui']['angleUnit']): number {
  return unit === 'deg' ? value * Math.PI / 180 : value
}

// Absolute heading deltas may wrap. Explicit relative turn commands retain their full angle.
export function wrapHeading(angle: number): number {
  const wrapped = angle % TAU
  if (wrapped >= Math.PI) return wrapped - TAU
  return wrapped < -Math.PI ? wrapped + TAU : wrapped
}

export function headingDelta(from: number, to: number): number {
  return wrapHeading(to - from)
}

export function bodyToField(point: Point, pose: Pose): Point {
  const cosine = Math.cos(pose.heading)
  const sine = Math.sin(pose.heading)
  return {
    x: pose.x + cosine * point.x - sine * point.y,
    y: pose.y + sine * point.x + cosine * point.y,
  }
}

export function fieldToBody(point: Point, pose: Pose): Point {
  const x = point.x - pose.x
  const y = point.y - pose.y
  const cosine = Math.cos(pose.heading)
  const sine = Math.sin(pose.heading)
  return { x: cosine * x + sine * y, y: -sine * x + cosine * y }
}

export function chassisToBody(point: Point, origin: Point): Point {
  return { x: point.x - origin.x, y: point.y - origin.y }
}

export function footprint(geometry: RobotGeometry, pose: Pose): Point[] {
  const x = geometry.length / 2
  const y = geometry.width / 2
  return [{ x, y }, { x: -x, y }, { x: -x, y: -y }, { x, y: -y }]
    .map(corner => bodyToField(chassisToBody(corner, geometry.poseOrigin), pose))
}

export interface FieldViewport {
  center: Point
  pixelsPerInch: number
}

export function fieldToScreen(point: Point, viewport: FieldViewport): Point {
  return {
    x: viewport.center.x + point.x * viewport.pixelsPerInch,
    y: viewport.center.y - point.y * viewport.pixelsPerInch,
  }
}

export function screenToField(point: Point, viewport: FieldViewport): Point {
  return {
    x: (point.x - viewport.center.x) / viewport.pixelsPerInch,
    y: (viewport.center.y - point.y) / viewport.pixelsPerInch,
  }
}

export interface Vector3 extends Point { z: number }

export function bodyToSdk(point: Vector3): Vector3 {
  return { x: -point.y, y: point.x, z: point.z }
}

export function sdkToBody(point: Vector3): Vector3 {
  return { x: point.y, y: -point.x, z: point.z }
}

// Mounted FTC robot yaw and Road Runner both use positive counterclockwise Z rotation.
export function sdkYawDelta(previous: number, current: number): number {
  return headingDelta(previous, current)
}

export function plannerToRoadRunner(pose: Pose): Pose {
  return { ...pose }
}

export const HUB_AXIS: Record<HubFacing, 'x' | 'y' | 'z'> = {
  FORWARD: 'y',
  BACKWARD: 'y',
  LEFT: 'x',
  RIGHT: 'x',
  UP: 'z',
  DOWN: 'z',
}

export function physicalDriveDimensions(geometry: RobotGeometry) {
  const { frontLeft, frontRight, backLeft, backRight } = geometry.wheels
  const front = (frontLeft.x + frontRight.x) / 2
  const back = (backLeft.x + backRight.x) / 2
  const left = (frontLeft.y + backLeft.y) / 2
  const right = (frontRight.y + backRight.y) / 2
  return {
    wheelbase: front - back,
    trackWidth: left - right,
    center: { x: (front + back) / 2, y: (left + right) / 2 },
  }
}

function rollingVector(angle: number): {cos: number; sin: number} {
  const quarterTurns = angle / (Math.PI / 2)
  if (Number.isSafeInteger(quarterTurns) && angle === quarterTurns * (Math.PI / 2)) {
    const quadrant = (quarterTurns % 4 + 4) % 4
    return { cos: [1, 0, -1, 0][quadrant], sin: [0, 1, 0, -1][quadrant] }
  }
  return { cos: Math.cos(angle), sin: Math.sin(angle) }
}

export function trackingWheelOffset(pod: Pick<TrackingPod, 'x' | 'y' | 'rollingDirection'>, origin: Point): number {
  const { x, y } = chassisToBody(pod, origin)
  const { cos, sin } = rollingVector(pod.rollingDirection)
  return x * sin - y * cos
}

// Determinant of the mean direction normal matrix. Orthogonal pairs give 0.25.
export const TRACKING_WHEEL_MIN_CONDITION = 1e-4

export function trackingWheelCondition(pods: Pick<TrackingPod, 'rollingDirection'>[]): number {
  if (pods.length < 2) return 0
  let xx = 0
  let xy = 0
  let yy = 0
  for (const pod of pods) {
    const { cos: cosine, sin: sine } = rollingVector(pod.rollingDirection)
    xx += cosine * cosine / pods.length
    xy += cosine * sine / pods.length
    yy += sine * sine / pods.length
  }
  return xx * yy - xy * xy
}

export function trackingWheelInPerTick(pod: Pick<TrackingPod, 'diameter' | 'countsPerRevolution'>): number | null {
  if (pod.countsPerRevolution === null || pod.countsPerRevolution <= 0 || pod.diameter <= 0) return null
  const scale = Math.PI * (pod.diameter / pod.countsPerRevolution)
  return Number.isFinite(scale) && scale > 0 ? scale : null
}

export interface TrackingWheelModel {
  name: string
  direction: Direction
  // Sensor position in the body frame, relative to the configured pose origin.
  x: number
  y: number
  cos: number
  sin: number
  signedOffset: number
  inPerTick: number
}

export function trackingWheelModel(pods: TrackingPod[], origin: Point): TrackingWheelModel[] {
  const condition = trackingWheelCondition(pods)
  if (!Number.isFinite(condition) || condition < TRACKING_WHEEL_MIN_CONDITION) {
    throw new Error('Use at least two tracking wheels with sufficiently different rolling directions.')
  }
  return pods.map(pod => {
    const inPerTick = trackingWheelInPerTick(pod)
    const position = chassisToBody(pod, origin)
    const signedOffset = trackingWheelOffset(pod, origin)
    if (inPerTick === null || !Number.isFinite(position.x) || !Number.isFinite(position.y)
      || !Number.isFinite(signedOffset)) {
      throw new Error(`Tracking wheel ${pod.name} requires finite geometry and positive decoded counts per wheel revolution.`)
    }
    return {
      name: pod.name, direction: pod.direction, ...position,
      ...rollingVector(pod.rollingDirection), signedOffset, inPerTick,
    }
  })
}

// Encoders supply decoded tick changes relative to SDK motor FORWARD. Each independent
// sign is applied once here. The same solve applies to velocities using ticks/s and rad/s.
export function solveTrackingWheelMotion(
  pods: TrackingPod[], origin: Point, rawTickDeltas: number[], yawDelta: number,
): Point {
  const model = trackingWheelModel(pods, origin)
  if (model.length !== rawTickDeltas.length || !Number.isFinite(yawDelta)
    || rawTickDeltas.some(value => !Number.isFinite(value))) {
    throw new Error('Provide one finite tick change per tracking wheel and a finite IMU yaw change.')
  }
  let xx = 0
  let xy = 0
  let yy = 0
  let rhsX = 0
  let rhsY = 0
  model.forEach((wheel, index) => {
    const distance = rawTickDeltas[index] * wheel.direction * wheel.inPerTick
    const translation = distance - wheel.signedOffset * yawDelta
    xx += wheel.cos * wheel.cos / model.length
    xy += wheel.cos * wheel.sin / model.length
    yy += wheel.sin * wheel.sin / model.length
    rhsX += wheel.cos * translation / model.length
    rhsY += wheel.sin * translation / model.length
  })
  const determinant = xx * yy - xy * xy
  const x = (yy * rhsX - xy * rhsY) / determinant
  const y = (xx * rhsY - xy * rhsX) / determinant
  if (!Number.isFinite(x) || !Number.isFinite(y)) throw new Error('Tracking wheel motion exceeds the finite numeric range.')
  return { x, y }
}

export function countsPerWheelRevolution(encoder: Project['robot']['drive']['motors'][WheelRole]['encoder']): number | null {
  const { countsPerMotorRev, motorRevolutionsPerWheelRevolution } = encoder
  return countsPerMotorRev === null || motorRevolutionsPerWheelRevolution === null
    ? null
    : countsPerMotorRev * motorRevolutionsPerWheelRevolution
}

export type IdealMotion = 'forward' | 'strafe-left' | 'turn-counterclockwise'

const standardMotion: Record<IdealMotion, Record<WheelRole, Direction>> = {
  forward: { frontLeft: 1, frontRight: 1, backLeft: 1, backRight: 1 },
  'strafe-left': { frontLeft: -1, frontRight: 1, backLeft: 1, backRight: -1 },
  'turn-counterclockwise': { frontLeft: -1, frontRight: 1, backLeft: -1, backRight: 1 },
}

export const STANDARD_ROLLERS: Record<WheelRole, 'positive' | 'negative'> = {
  frontLeft: 'positive', frontRight: 'negative', backLeft: 'negative', backRight: 'positive',
}

export function correctedDriveEncoder(sdkReading: number, motor: Direction, encoder: Direction): number {
  return sdkReading * motor * encoder
}

interface IdealWheelSign {
  wheel: Direction
  motor: Direction
  sdkEncoder: Direction
  rawEncoder: Direction
  encoder: Direction
}

function multiplySign(a: Direction, b: Direction): Direction {
  return a === b ? 1 : -1
}

export function idealWheelSigns(project: Project, motion: IdealMotion): Record<WheelRole, IdealWheelSign> {
  function signs(role: WheelRole): IdealWheelSign {
    const wheel = standardMotion[motion][role]
    const { direction, encoder } = project.robot.drive.motors[role]
    const motor = multiplySign(wheel, direction)
    const rawEncoder = multiplySign(wheel, encoder.direction)
    return { wheel, motor, rawEncoder, sdkEncoder: multiplySign(rawEncoder, direction), encoder: wheel }
  }
  return Object.fromEntries(WHEEL_ROLES.map(role => [role, signs(role)])) as Record<WheelRole, IdealWheelSign>
}

import { z } from 'zod'

export const WHEEL_ROLES = ['frontLeft', 'frontRight', 'backLeft', 'backRight'] as const
export type WheelRole = typeof WHEEL_ROLES[number]
export const HUB_FACINGS = ['UP', 'DOWN', 'FORWARD', 'BACKWARD', 'LEFT', 'RIGHT'] as const
export type HubFacing = typeof HUB_FACINGS[number]

const finite = z.number().finite()
const sign = z.union([z.literal(1), z.literal(-1)])
const point = z.object({ x: finite, y: finite }).strict()
const pose = point.extend({ heading: finite })
const wheel = point.extend({
  diameter: finite,
  // Sign of the visible top roller axle's dy/dx slope in body axes.
  roller: z.enum(['positive', 'negative']),
})
const motor = z.object({
  name: z.string(),
  direction: sign,
  encoder: z.object({
    source: z.literal('motor'),
    // Relative to SDK motor FORWARD, independently of its operational direction.
    direction: sign,
    countsPerMotorRev: finite.nullable(),
    motorRevolutionsPerWheelRevolution: finite.nullable(),
  }).strict(),
  hub: z.string().optional(),
  port: finite.optional(),
}).strict()

function byWheel<T extends z.ZodTypeAny>(schema: T) {
  return z.object({
    frontLeft: schema,
    frontRight: schema,
    backLeft: schema,
    backRight: schema,
  }).strict()
}

const pod = point.extend({
  name: z.string(),
  rollingDirection: finite,
  direction: sign,
  diameter: finite,
  countsPerRevolution: finite.nullable(),
  // Derived cache for readable legacy files. Geometry remains authoritative.
  signedOffset: finite.default(0),
})

const calibrationValues = {
  inPerTick: finite.nullable(),
  lateralInPerTick: finite.nullable(),
  effectiveTrackWidth: finite.nullable(),
  kS: finite.nullable(),
  kV: finite.nullable(),
  kA: finite.nullable(),
  axialGain: finite.nullable(),
  lateralGain: finite.nullable(),
  headingGain: finite.nullable(),
  axialVelGain: finite.nullable(),
  lateralVelGain: finite.nullable(),
  headingVelGain: finite.nullable(),
}

export const CALIBRATION_KEYS = Object.keys(calibrationValues) as (keyof typeof calibrationValues)[]
export const KINEMATICS_KEYS = ['inPerTick', 'lateralInPerTick', 'effectiveTrackWidth'] as const

const step = z.discriminatedUnion('type', [
  point.extend({ type: z.literal('line') }),
  point.extend({ type: z.literal('spline'), startTangent: finite, endTangent: finite }),
  z.object({ type: z.literal('turn'), angle: finite }).strict(),
  z.object({ type: z.literal('wait'), seconds: finite }).strict(),
])

export const projectSchema = z.object({
  schemaVersion: z.literal(1),
  name: z.string(),
  robot: z.object({
    geometry: z.object({
      length: finite,
      width: finite,
      poseOrigin: point,
      wheels: byWheel(wheel),
    }).strict(),
    drive: z.object({
      type: z.literal('mecanum'),
      motors: byWheel(motor),
    }).strict(),
    imu: z.object({
      name: z.string(),
      logoFacing: z.enum(HUB_FACINGS),
      usbFacing: z.enum(HUB_FACINGS),
    }).strict(),
    localization: z.object({
      type: z.enum(['drive-encoders', 'two-pod', 'tracking-wheels']),
      pods: z.array(pod),
    }).strict(),
  }).strict(),
  calibration: z.object({
    provenance: z.enum(['unknown', 'assumed', 'measured']),
    basis: z.string().nullable(),
    ...calibrationValues,
  }).strict(),
  limits: z.object({
    maxWheelVel: finite,
    minProfileAccel: finite,
    maxProfileAccel: finite,
    maxAngVel: finite,
    maxAngAccel: finite,
  }).strict(),
  field: z.object({ width: finite, height: finite, grid: finite }).strict(),
  routine: z.object({ start: pose, steps: z.array(step) }).strict(),
  exportTarget: z.literal('roadrunner-1.0'),
  ui: z.object({
    distanceUnit: z.enum(['in', 'mm']),
    angleUnit: z.enum(['deg', 'rad']),
  }).strict(),
}).strict()

export type Project = z.infer<typeof projectSchema>
export type ProjectStep = z.infer<typeof step>
export type Step = ProjectStep
export type Point = z.infer<typeof point>
export type Pose = z.infer<typeof pose>
export type TrackingPod = z.infer<typeof pod>
export type Direction = z.infer<typeof sign>
export type RobotGeometry = Project['robot']['geometry']
export type Calibration = Project['calibration']

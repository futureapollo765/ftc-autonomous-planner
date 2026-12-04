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
  // The REV motor channel exposes the passive encoder even if its power socket is empty.
  encoderSource: z.object({ hub: z.string(), channel: finite.nullable(), hardwareName: z.string().optional() }).strict().optional(),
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

const pedroValues = {
  maxForwardVelocity: finite.nullable(), maxStrafeVelocity: finite.nullable(),
  forwardDeceleration: finite.nullable(), strafeDeceleration: finite.nullable(),
  headingP: finite.nullable(), forwardP: finite.nullable(), strafeP: finite.nullable(),
  forwardSecondaryP: finite.nullable().optional(), strafeSecondaryP: finite.nullable().optional(),
  brakeFeedforward: finite.nullable(), coastP: finite.nullable(), coastFeedforward: finite.nullable(),
  forwardLinearBrake: finite.nullable(), strafeLinearBrake: finite.nullable(),
  forwardQuadraticBrake: finite.nullable(), strafeQuadraticBrake: finite.nullable(),
  headingLinearBrake: finite.nullable(), headingQuadraticBrake: finite.nullable(),
  positionTolerance: finite.nullable(), headingTolerance: finite.nullable(),
  velocityTolerance: finite.nullable(), pathTimeoutSeconds: finite.nullable(),
}
export const PEDRO_CALIBRATION_KEYS = Object.keys(pedroValues) as (keyof typeof pedroValues)[]
const pedroCalibration = z.object({
  provenance: z.enum(['unknown', 'assumed', 'measured']), basis: z.string().nullable(), ...pedroValues,
}).strict().transform(tuning => {
  const legacy = tuning.forwardSecondaryP === undefined || tuning.strafeSecondaryP === undefined
  const reviewed = !legacy || tuning.provenance === 'assumed'
  // Old assumed projects used one gain at all distances. A measured primary says
  // nothing about the missing secondary measurement.
  return {
    ...tuning,
    provenance: reviewed ? tuning.provenance : 'unknown' as const,
    basis: reviewed ? tuning.basis : null,
    forwardSecondaryP: tuning.forwardSecondaryP === undefined ? (tuning.provenance === 'assumed' ? tuning.forwardP : null) : tuning.forwardSecondaryP,
    strafeSecondaryP: tuning.strafeSecondaryP === undefined ? (tuning.provenance === 'assumed' ? tuning.strafeP : null) : tuning.strafeSecondaryP,
  }
})

const pedroRuntime = z.object({
  maxDrivePower: finite, maxPathSpeed: finite, useStartupPowerRamp: z.boolean(), headingKpLimit: finite, headingDeadbandDegrees: finite,
  maxHeadingFeedback: finite, driveStartupPowerPerSecond: finite,
  useSavedCalibration: z.boolean(), requireSavedCalibration: z.boolean(), savedProfileId: z.string(),
}).strict()

export const DEFAULT_PEDRO_RUNTIME: z.infer<typeof pedroRuntime> = {
  maxDrivePower: 1, maxPathSpeed: 1, useStartupPowerRamp: false, headingKpLimit: 1.5, headingDeadbandDegrees: 0.25,
  maxHeadingFeedback: 0.15, driveStartupPowerPerSecond: 1,
  useSavedCalibration: true, requireSavedCalibration: false, savedProfileId: 'ftcplan',
}

const deviceBase = {
  id: z.string(), label: z.string(), hardwareName: z.string(), enabled: z.boolean(),
  hub: z.string().optional(), port: finite.optional(),
  mount: pose, direction: sign,
}
const device = z.discriminatedUnion('kind', [
  z.object({...deviceBase, kind: z.literal('motor'), mode: z.enum(['power', 'velocity']),
    maxPower: finite, zeroPowerBehavior: z.enum(['BRAKE', 'FLOAT']),
    countsPerRevolution: finite.nullable(), maxRpm: finite.nullable(),
    velocityPidf: z.object({p: finite, i: finite, d: finite, f: finite}).strict().nullable(),
  }).strict(),
  z.object({...deviceBase, kind: z.literal('servo'), minPosition: finite, maxPosition: finite, stopPosition: finite.nullable()}).strict(),
  z.object({...deviceBase, kind: z.literal('continuous-servo'), maxPower: finite}).strict(),
])
const actuatorGroup = z.object({
  id: z.string(), label: z.string(),
  members: z.array(z.union([
    z.object({deviceId: z.string(), scale: finite, command: z.literal('velocity').optional()}).strict(),
    z.object({deviceId: z.string(), position: z.object({negative: finite.nullable(), positive: finite.nullable()}).strict()}).strict(),
  ])),
}).strict()

const deviceStep = z.object({type: z.literal('device'), deviceId: z.string(),
  command: z.enum(['power', 'velocity', 'position', 'stop']), value: finite.optional(),
}).strict()
const pathMarker = deviceStep.omit({type:true}).extend({id:z.string(), progress:finite}).strict()
const markers = z.array(pathMarker).optional()

const moveTiming = z.discriminatedUnion('mode', [
  z.object({ mode: z.literal('speed'), speed: finite }).strict(),
  z.object({ mode: z.literal('duration'), seconds: finite }).strict(),
])
const timing = moveTiming.optional()

const step = z.discriminatedUnion('type', [
  point.extend({ type: z.literal('line'), markers, timing }),
  point.extend({ type: z.literal('bezier'), control1: point, control2: point,
    headingMode: z.enum(['constant', 'linear', 'tangent']).default('constant'), endHeading: finite.optional(), markers, timing,
  }),
  point.extend({ type: z.literal('spline'), startTangent: finite, endTangent: finite, markers, timing }),
  z.object({ type: z.literal('turn'), angle: finite }).strict(),
  z.object({ type: z.literal('wait'), seconds: finite }).strict(),
  deviceStep,
])

export const projectSchema = z.object({
  schemaVersion: z.literal(1),
  name: z.string(),
  robot: z.object({
    devices: z.array(device).optional(),
    actuatorGroups: z.array(actuatorGroup).optional(),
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
      mountingMode: z.enum(['cardinal', 'arbitrary']).optional(),
      rotationDegrees: z.object({ z: finite, y: finite, x: finite }).strict().optional(),
      orientationConfirmed: z.boolean().optional(),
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
  pedroCalibration: pedroCalibration.optional(),
  pedroRuntime: pedroRuntime.partial().optional(),
  limits: z.object({
    maxWheelVel: finite,
    minProfileAccel: finite,
    maxProfileAccel: finite,
    maxAngVel: finite,
    maxAngAccel: finite,
  }).strict(),
  field: z.object({ width: finite, height: finite, grid: finite, layout: z.enum(['grid', 'biobuzz-2026']).optional() }).strict(),
  routine: z.object({ start: pose, steps: z.array(step) }).strict(),
  exportTarget: z.enum(['roadrunner-1.0', 'pedro-3.0']),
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
/** Older projects use the pod name itself as the Robot Controller motor-channel name. */
export function podHardwareName(pod: TrackingPod): string {
  return pod.encoderSource?.hardwareName ?? pod.name
}
export function updatePodEncoderSource(pod: TrackingPod, patch: Partial<NonNullable<TrackingPod['encoderSource']>>): void {
  const source = { hub: '', channel: null, ...pod.encoderSource, ...patch }
  if (!source.hardwareName) delete source.hardwareName
  pod.encoderSource = source.hub || source.channel !== null || source.hardwareName ? source : undefined
}
export type Direction = z.infer<typeof sign>
export type RobotGeometry = Project['robot']['geometry']
export type Calibration = Project['calibration']

export type PedroCalibration = z.infer<typeof pedroCalibration>
export type Device = z.infer<typeof device>
export type ActuatorGroup = z.infer<typeof actuatorGroup>
export type DeviceStep = z.infer<typeof deviceStep>
export type PathMarker = z.infer<typeof pathMarker>

export type MoveTiming = z.infer<typeof moveTiming>

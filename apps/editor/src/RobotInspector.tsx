import { useEffect, useRef, useState } from 'react'
import {
  acknowledgeCalibration, CALIBRATION_KEYS, calibrationStatus, HUB_FACINGS, WHEEL_ROLES,
} from '../../../packages/project/index.ts'
import type { Point, Project, WheelRole } from '../../../packages/project/index.ts'
import {
  countsPerWheelRevolution, displayAngle, displayDistance, idealWheelSigns, physicalDriveDimensions,
  storedAngle, storedDistance, trackingWheelOffset,
} from '../../../packages/geometry/index.ts'
import type { IdealMotion } from '../../../packages/geometry/index.ts'
import './robot-inspector.css'

interface RobotInspectorProps {
  project: Project
  onChange: (mutate: (draft: Project) => void) => void
}

const wheelNames: Record<WheelRole, string> = {
  frontLeft: 'Front left', frontRight: 'Front right', backLeft: 'Back left', backRight: 'Back right',
}
const wheelLabels: Record<WheelRole, string> = {
  frontLeft: 'FL', frontRight: 'FR', backLeft: 'BL', backRight: 'BR',
}
const motions = [
  ['forward', 'Forward'], ['strafe-left', 'Strafe left'], ['turn-counterclockwise', 'Turn counterclockwise'],
] as const

const displayNumber = (value: number) => Number(value.toPrecision(10)).toString()
const sign = (value: number) => value > 0 ? '+' : '−'

interface NumberEditorProps {
  label: string
  value: number | null
  onValueChange: (value: number) => void
  onClear?: () => void
}

function NumberEditor({ label, value, onValueChange, onClear }: NumberEditorProps) {
  const [text, setText] = useState<string | null>(null)
  return <label className="field">
    <span>{label}</span>
    <input
      type="number"
      inputMode="decimal"
      step="any"
      value={text ?? (value === null ? '' : displayNumber(value))}
      placeholder={onClear ? 'Unknown' : undefined}
      onFocus={() => setText(value === null ? '' : displayNumber(value))}
      onBlur={() => setText(null)}
      onChange={event => {
        const { value: nextText, valueAsNumber, validity } = event.currentTarget
        setText(nextText)
        if (Number.isFinite(valueAsNumber)) onValueChange(valueAsNumber)
        else if (!nextText && !validity.badInput) onClear?.()
      }}
    />
  </label>
}

function drawRobot(canvas: HTMLCanvasElement, project: Project, motion: IdealMotion) {
  const { width, height } = canvas.getBoundingClientRect()
  if (width === 0 || height === 0) return
  const density = window.devicePixelRatio || 1
  canvas.width = Math.round(width * density)
  canvas.height = Math.round(height * density)
  const context = canvas.getContext('2d')
  if (!context) return
  context.setTransform(density, 0, 0, density, 0, 0)
  context.clearRect(0, 0, width, height)

  const { geometry } = project.robot
  const tireExtent = (key: 'x' | 'y') => Math.max(...WHEEL_ROLES.map(role => {
    const wheel = geometry.wheels[role]
    return Math.abs(wheel[key]) + Math.abs(wheel.diameter) / 2
  }))
  const scale = Math.min(width * 0.66 / Math.max(geometry.width, tireExtent('y') * 2, 1),
    height * 0.72 / Math.max(geometry.length, tireExtent('x') * 2, 1))
  const screen = ({ x, y }: Point): Point => ({ x: width / 2 - y * scale, y: height / 2 - x * scale })
  const stroke = (from: Point, to: Point) => {
    context.beginPath()
    context.moveTo(from.x, from.y)
    context.lineTo(to.x, to.y)
    context.stroke()
  }

  const theme = getComputedStyle(canvas)
  const color = (key: string, fallback: string) => theme.getPropertyValue(key).trim() || fallback
  const muted = color('--muted', '#9da9b2')
  const ink = color('--text', '#eef3ee')
  const accent = color('--accent', '#afef91')
  const border = color('--border', '#50636d')

  const topLeft = screen({ x: geometry.length / 2, y: geometry.width / 2 })
  context.fillStyle = 'rgba(140, 163, 170, 0.11)'
  context.strokeStyle = border
  context.lineWidth = 1.5
  context.fillRect(topLeft.x, topLeft.y, geometry.width * scale, geometry.length * scale)
  context.strokeRect(topLeft.x, topLeft.y, geometry.width * scale, geometry.length * scale)

  context.strokeStyle = accent
  context.lineWidth = 2
  const nose = screen({ x: geometry.length / 2, y: 0 })
  stroke({ x: nose.x - 13, y: nose.y }, { x: nose.x + 13, y: nose.y })
  context.fillStyle = accent
  context.font = '600 11px IBM Plex Mono, monospace'
  context.textAlign = 'center'
  context.fillText('FRONT +X', nose.x, Math.max(15, nose.y - 13))

  const origin = screen(geometry.poseOrigin)
  if (origin.x >= 0 && origin.x <= width && origin.y >= 0 && origin.y <= height) {
    context.strokeStyle = muted
    context.setLineDash([3, 4])
    stroke({ x: topLeft.x, y: origin.y }, { x: width - topLeft.x, y: origin.y })
    stroke({ x: origin.x, y: topLeft.y }, { x: origin.x, y: height - topLeft.y })
    context.setLineDash([])
    context.strokeStyle = accent
    context.beginPath()
    context.arc(origin.x, origin.y, 4, 0, 2 * Math.PI)
    context.stroke()
    context.textAlign = 'left'
    context.fillText('POSE', origin.x + 9, origin.y - 8)
  }

  const signs = idealWheelSigns(project, motion)
  for (const role of WHEEL_ROLES) {
    const wheel = geometry.wheels[role]
    const wheelCenter = screen(wheel)
    const halfLength = Math.max(3, wheel.diameter * scale / 2)
    const halfWidth = Math.min(10, Math.max(5, scale * 0.72))
    context.fillStyle = 'rgba(18, 26, 33, .96)'
    context.fillRect(wheelCenter.x - halfWidth, wheelCenter.y - halfLength, halfWidth * 2, halfLength * 2)
    context.strokeStyle = ink
    context.strokeRect(wheelCenter.x - halfWidth, wheelCenter.y - halfLength, halfWidth * 2, halfLength * 2)
    context.strokeStyle = muted
    context.lineWidth = 1
    const roller = wheel.roller === 'positive' ? 1 : -1
    const rollerHalfWidth = Math.min(halfWidth - 2, halfLength / 3)
    for (const row of [-1, 0, 1]) {
      const y = wheelCenter.y + row * halfLength / 2
      stroke({ x: wheelCenter.x - rollerHalfWidth, y: y - rollerHalfWidth * roller },
        { x: wheelCenter.x + rollerHalfWidth, y: y + rollerHalfWidth * roller })
    }

    const left = role === 'frontLeft' || role === 'backLeft'
    const x = wheelCenter.x + (left ? -1 : 1) * (halfWidth + 13)
    const tipY = wheelCenter.y - signs[role].wheel * 12
    const baseY = wheelCenter.y + signs[role].wheel * 12
    const wingY = tipY + signs[role].wheel * 5
    context.strokeStyle = accent
    context.lineWidth = 1.5
    stroke({ x, y: baseY }, { x, y: tipY })
    stroke({ x, y: tipY }, { x: x - 4, y: wingY })
    stroke({ x, y: tipY }, { x: x + 4, y: wingY })
    context.fillStyle = ink
    context.textAlign = left ? 'right' : 'left'
    context.fillText(wheelLabels[role], x + (left ? -7 : 7), wheelCenter.y + 4)
  }
}

function RobotDiagram({ project, motion }: { project: Project; motion: IdealMotion }) {
  const canvas = useRef<HTMLCanvasElement>(null)
  useEffect(() => {
    const element = canvas.current
    if (!element) return
    const render = () => drawRobot(element, project, motion)
    const observer = new ResizeObserver(render)
    observer.observe(element)
    render()
    return () => observer.disconnect()
  }, [project, motion])
  return <canvas ref={canvas} className="robot-diagram" role="img"
    aria-label="Top-down chassis with the designated front, pose origin, wheel positions, roller slopes and ideal wheel directions" />
}

const calibrationLabels: Record<typeof CALIBRATION_KEYS[number], string> = {
  inPerTick: 'Forward scale',
  lateralInPerTick: 'Lateral scale',
  effectiveTrackWidth: 'Effective track width',
  kS: 'Static feedforward (V)',
  kV: 'Velocity feedforward (V·s/in)',
  kA: 'Acceleration feedforward (V·s²/in)',
  axialGain: 'Axial position gain',
  lateralGain: 'Lateral position gain',
  headingGain: 'Heading position gain',
  axialVelGain: 'Axial velocity gain',
  lateralVelGain: 'Lateral velocity gain',
  headingVelGain: 'Heading velocity gain',
}

export function RobotInspector({ project, onChange }: RobotInspectorProps) {
  const [motion, setMotion] = useState<IdealMotion>('forward')
  const [wheelRole, setWheelRole] = useState<WheelRole>('frontLeft')
  const { robot, ui, calibration, limits } = project
  const { geometry, imu, drive, localization } = robot
  const dimensions = physicalDriveDimensions(geometry)
  const wheel = geometry.wheels[wheelRole]
  const motor = drive.motors[wheelRole]
  const wheelCounts = countsPerWheelRevolution(motor.encoder)
  const idealSigns = idealWheelSigns(project, motion)
  const status = calibrationStatus(project)

  const toDistance = (value: number) => displayDistance(value, ui.distanceUnit)
  const fromDistance = (value: number) => storedDistance(value, ui.distanceUnit)
  const toAngle = (value: number) => displayAngle(value, ui.angleUnit)
  const fromAngle = (value: number) => storedAngle(value, ui.angleUnit)
  const distanceField = (label: string, value: number, setter: (value: number) => void) =>
    <NumberEditor label={`${label} (${ui.distanceUnit})`} value={toDistance(value)}
      onValueChange={value => setter(fromDistance(value))} />

  const setPoseOrigin = (draft: Project, point: Point) => {
    draft.robot.geometry.poseOrigin = point
    for (const pod of draft.robot.localization.pods) pod.signedOffset = trackingWheelOffset(pod, point)
  }
  const setDriveSpan = (axis: 'x' | 'y', value: number) => onChange(draft => {
    const wheelPositions = draft.robot.geometry.wheels
    const { wheelbase, trackWidth } = physicalDriveDimensions(draft.robot.geometry)
    const shift = (value - (axis === 'x' ? wheelbase : trackWidth)) / 2
    const positiveRoles = axis === 'x' ? ['frontLeft', 'frontRight'] : ['frontLeft', 'backLeft']
    for (const role of WHEEL_ROLES) {
      wheelPositions[role][axis] += positiveRoles.includes(role) ? shift : -shift
    }
  })

  return <section className="panel robot-inspector" aria-labelledby="robot-inspector-title">
    <div className="robot-inspector-header">
      <h2 id="robot-inspector-title">Robot configuration</h2>
      <span className="muted">4-wheel mecanum</span>
    </div>
    <div className="robot-stage">
      <RobotDiagram project={project} motion={motion} />
      <div className="robot-motion" role="group" aria-label="Ideal motion">
        {motions.map(([id, label]) =>
          <button className="button" type="button" key={id} aria-pressed={id === motion} onClick={() => setMotion(id)}>{label}</button>)}
      </div>
      <table className="robot-signs" aria-label="Ideal wheel and encoder signs">
        <thead><tr><th scope="col">Ideal signs</th>{WHEEL_ROLES.map(role => <th scope="col" key={role}>{wheelLabels[role]}</th>)}</tr></thead>
        <tbody>
          {([
            ['Wheel travel', 'wheel'], ['Motor output', 'motor'], ['SDK encoder', 'sdkEncoder'], ['Localizer encoder', 'encoder'],
          ] as const).map(([label, key]) => <tr key={key}><th scope="row">{label}</th>
            {WHEEL_ROLES.map(role => <td key={role}>{sign(idealSigns[role][key])}</td>)}</tr>)}
        </tbody>
      </table>
    </div>

    <details open>
      <summary>Chassis and wheels</summary>
      <div className="robot-fields">
        {distanceField('Body length', geometry.length, value => onChange(draft => { draft.robot.geometry.length = value }))}
        {distanceField('Body width', geometry.width, value => onChange(draft => { draft.robot.geometry.width = value }))}
        {distanceField('Pose origin x', geometry.poseOrigin.x,
          value => onChange(draft => setPoseOrigin(draft, { ...draft.robot.geometry.poseOrigin, x: value })))}
        {distanceField('Pose origin y', geometry.poseOrigin.y,
          value => onChange(draft => setPoseOrigin(draft, { ...draft.robot.geometry.poseOrigin, y: value })))}
        {distanceField('Wheelbase', dimensions.wheelbase, value => setDriveSpan('x', value))}
        {distanceField('Physical track width', dimensions.trackWidth, value => setDriveSpan('y', value))}
      </div>
      <button className="button robot-center" type="button" onClick={() => onChange(draft => setPoseOrigin(draft, dimensions.center))}>
        Center pose on drive
      </button>
    </details>

    <details open>
      <summary>Wheel and motor</summary>
      <div className="robot-wheel-select" role="group" aria-label="Wheel to configure">
        {WHEEL_ROLES.map(role => <button className="button" key={role} type="button" aria-label={wheelNames[role]}
          aria-pressed={role === wheelRole} onClick={() => setWheelRole(role)}>{wheelLabels[role]}</button>)}
      </div>
      <div className="robot-fields" key={wheelRole}>
        {distanceField('Wheel x', wheel.x, value => onChange(draft => { draft.robot.geometry.wheels[wheelRole].x = value }))}
        {distanceField('Wheel y', wheel.y, value => onChange(draft => { draft.robot.geometry.wheels[wheelRole].y = value }))}
        {distanceField('Wheel diameter', wheel.diameter,
          value => onChange(draft => { draft.robot.geometry.wheels[wheelRole].diameter = value }))}
        <label className="field"><span>Top roller axle slope</span>
          <select value={wheel.roller} onChange={event => {
            const value = event.currentTarget.value as typeof wheel.roller
            onChange(draft => { draft.robot.geometry.wheels[wheelRole].roller = value })
          }}>
            <option value="positive">Positive (+dy/+dx)</option>
            <option value="negative">Negative (−dy/+dx)</option>
          </select>
        </label>
        <label className="field"><span>Motor hardware-map name</span>
          <input value={motor.name} onChange={event => {
            const value = event.currentTarget.value
            onChange(draft => { draft.robot.drive.motors[wheelRole].name = value })
          }} />
        </label>
        <label className="field"><span>Motor direction</span>
          <select value={motor.direction} onChange={event => {
            const value = event.currentTarget.value === '1' ? 1 : -1
            onChange(draft => { draft.robot.drive.motors[wheelRole].direction = value })
          }}>
            <option value={1}>Forward</option><option value={-1}>Reverse</option>
          </select>
        </label>
        <label className="field"><span>Encoder source</span><input readOnly value="Drive motor" /></label>
        <label className="field"><span>Encoder direction</span>
          <select value={motor.encoder.direction} onChange={event => {
            const value = event.currentTarget.value === '1' ? 1 : -1
            onChange(draft => { draft.robot.drive.motors[wheelRole].encoder.direction = value })
          }}>
            <option value={1}>Positive</option><option value={-1}>Negative</option>
          </select>
        </label>
        <NumberEditor label="Decoded counts per motor rev" value={motor.encoder.countsPerMotorRev}
          onValueChange={value => onChange(draft => { draft.robot.drive.motors[wheelRole].encoder.countsPerMotorRev = value })}
          onClear={() => onChange(draft => { draft.robot.drive.motors[wheelRole].encoder.countsPerMotorRev = null })} />
        <NumberEditor label="Motor revs per wheel rev" value={motor.encoder.motorRevolutionsPerWheelRevolution}
          onValueChange={value => onChange(draft => { draft.robot.drive.motors[wheelRole].encoder.motorRevolutionsPerWheelRevolution = value })}
          onClear={() => onChange(draft => { draft.robot.drive.motors[wheelRole].encoder.motorRevolutionsPerWheelRevolution = null })} />
      </div>
      <p className="muted robot-note">Counts use the encoder’s decoded ticks per motor shaft revolution. Encoder direction is relative to the SDK motor’s Forward counts.</p>
      <div className="robot-metrics"><div><span>Decoded counts per wheel rev</span>
        <strong>{wheelCounts !== null && Number.isFinite(wheelCounts) ? displayNumber(wheelCounts) : 'Unknown'}</strong>
      </div></div>
    </details>

    <details>
      <summary>Hardware bindings</summary>
      <div className="robot-fields">
        <label className="field robot-wide"><span>IMU hardware-map name</span>
          <input value={imu.name} onChange={event => {
            const value = event.currentTarget.value
            onChange(draft => { draft.robot.imu.name = value })
          }} />
        </label>
        {([['logoFacing', 'Logo faces'], ['usbFacing', 'USB ports face']] as const).map(([key, label]) =>
          <label key={key} className="field"><span>{label}</span>
            <select value={imu[key]} onChange={event => {
              const value = event.currentTarget.value as typeof imu[typeof key]
              onChange(draft => { draft.robot.imu[key] = value })
            }}>
              {HUB_FACINGS.map(facing => <option key={facing}>{facing}</option>)}
            </select>
          </label>)}
        <label className="field robot-wide"><span>Localization</span>
          <select value={localization.type} onChange={event => {
            const type = event.currentTarget.value as typeof localization.type
            onChange(draft => { draft.robot.localization.type = type })
          }}>
            <option value="drive-encoders">Drive encoders and IMU</option>
            <option value="two-pod" disabled>Two pods · geometry only</option>
          </select>
        </label>
      </div>
      <h3>{wheelNames[wheelRole]} wiring reference</h3>
      <div className="robot-fields" key={wheelRole}>
        <label className="field"><span>Hub label</span><input value={motor.hub ?? ''} onChange={event => {
          const value = event.currentTarget.value
          onChange(draft => { draft.robot.drive.motors[wheelRole].hub = value || undefined })
        }} /></label>
        <NumberEditor label="Hub motor port" value={motor.port ?? null}
          onValueChange={value => onChange(draft => { draft.robot.drive.motors[wheelRole].port = value })}
          onClear={() => onChange(draft => { delete draft.robot.drive.motors[wheelRole].port })} />
      </div>
      <p className="muted robot-note">Configure the devices by name in the Robot Controller. Hub labels and ports are wiring notes.</p>
    </details>

    <details>
      <summary>Motion and calibration <span className="robot-status">{status}</span></summary>
      <div className="robot-fields">
        {([
          ['maxWheelVel', 'Max wheel velocity', 's'],
          ['minProfileAccel', 'Min profile acceleration', 's²'],
          ['maxProfileAccel', 'Max profile acceleration', 's²'],
          ['maxAngVel', 'Max angular velocity', 's'],
          ['maxAngAccel', 'Max angular acceleration', 's²'],
        ] as const).map(([key, label, time]) => {
          const angular = key === 'maxAngVel' || key === 'maxAngAccel'
          const unit = angular ? ui.angleUnit : ui.distanceUnit
          return <NumberEditor key={key} label={`${label} (${unit}/${time})`}
            value={angular ? toAngle(limits[key]) : toDistance(limits[key])} onValueChange={value => onChange(draft => {
              draft.limits[key] = angular ? fromAngle(value) : fromDistance(value)
            })} />
        })}
      </div>
      <h3>Calibrated values</h3>
      <div className="robot-fields">
        {CALIBRATION_KEYS.map(key => {
          const value = calibration[key]
          const hasDistance = key === 'inPerTick' || key === 'lateralInPerTick' || key === 'effectiveTrackWidth'
          const unit = hasDistance ? ` (${ui.distanceUnit}${key === 'effectiveTrackWidth' ? '' : '/tick'})` : ''
          const changeCalibration = (next: number | null) => onChange(draft => {
            draft.calibration[key] = next
            draft.calibration.provenance = 'unknown'
            draft.calibration.basis = null
          })
          return <NumberEditor key={key} label={calibrationLabels[key] + unit}
            value={value !== null && hasDistance ? toDistance(value) : value}
            onValueChange={next => changeCalibration(hasDistance ? fromDistance(next) : next)}
            onClear={() => changeCalibration(null)} />
        })}
      </div>
      <div className="robot-calibration-actions">
        {(['assumed', 'measured'] as const).map(provenance => <button className="button" key={provenance} type="button"
          onClick={() => onChange(draft => { draft.calibration = acknowledgeCalibration(draft, provenance).calibration })}>
          Record as {provenance}
        </button>)}
      </div>
      {status === 'stale' && <p className="robot-note warning">Geometry or hardware changed. Review calibration before export.</p>}
      {status === 'assumed' && <p className="robot-note warning">These are assumed values for software verification. Measure and tune on your robot before use.</p>}
    </details>
  </section>
}

export default RobotInspector

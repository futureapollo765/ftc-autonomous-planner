import { useEffect, useRef, useState, type PointerEvent } from 'react'
import {
  acknowledgeCalibration, CALIBRATION_KEYS, calibrationStatus, HUB_FACINGS, WHEEL_ROLES,
} from '../../../packages/project/index.ts'
import type { Point, Project, TrackingPod, WheelRole } from '../../../packages/project/index.ts'
import {
  countsPerWheelRevolution, displayAngle, displayDistance, idealWheelSigns, physicalDriveDimensions,
  storedAngle, storedDistance, trackingWheelInPerTick, trackingWheelOffset,
} from '../../../packages/geometry/index.ts'
import type { IdealMotion } from '../../../packages/geometry/index.ts'
import './robot-inspector.css'
import { PedroSettings } from './PedroSettings.tsx'
import { DeviceInspector } from './DeviceInspector.tsx'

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
  const [draft, setDraft] = useState<{text:string; value:number|null} | null>(null)
  const currentDraft = draft && (draft.value === value || (draft.value !== null && value !== null && Math.abs(draft.value - value) < 1e-12 * Math.max(1, Math.abs(value))))
  return <label className="field">
    <span>{label}</span>
    <input
      type="number"
      inputMode="decimal"
      step="any"
      value={currentDraft ? draft.text : (value === null ? '' : displayNumber(value))}
      placeholder={onClear ? 'Unknown' : undefined}
      onFocus={() => setDraft({text:value === null ? '' : displayNumber(value), value})}
      onBlur={() => setDraft(null)}
      onChange={event => {
        const { value: nextText, valueAsNumber, validity } = event.currentTarget
        const cleared = !nextText && !validity.badInput && onClear
        setDraft({text:nextText, value:Number.isFinite(valueAsNumber) ? valueAsNumber : cleared ? null : value})
        if (Number.isFinite(valueAsNumber)) onValueChange(valueAsNumber)
        else if (!nextText && !validity.badInput) onClear?.()
      }}
    />
  </label>
}

function robotViewport(canvas: HTMLCanvasElement, project: Project) {
  const { width, height } = canvas.getBoundingClientRect()
  const { geometry, localization } = project.robot
  const tireExtent = (key: 'x' | 'y') => Math.max(...WHEEL_ROLES.map(role => {
    const wheel = geometry.wheels[role]
    return Math.abs(wheel[key]) + Math.abs(wheel.diameter) / 2
  }))
  const podExtent = (key: 'x' | 'y') => Math.max(0, ...localization.pods.map(pod =>
    Math.abs(pod[key]) + Math.abs(pod.diameter) / 2))
  const deviceExtent = (key: 'x' | 'y') => Math.max(0, ...(project.robot.devices ?? []).map(device => Math.abs(device.mount[key]) + 2))
  const scale = Math.min(width * 0.66 / Math.max(geometry.width, tireExtent('y') * 2, podExtent('y') * 2, deviceExtent('y') * 2, 1),
    height * 0.72 / Math.max(geometry.length, tireExtent('x') * 2, podExtent('x') * 2, deviceExtent('x') * 2, 1))
  const screen = ({ x, y }: Point): Point => ({ x: width / 2 - y * scale, y: height / 2 - x * scale })
  return { width, height, scale, screen }
}

type DeviceDrag = Point & { id: string; grab: Point }

function drawRobot(canvas: HTMLCanvasElement, project: Project, motion: IdealMotion, selectedPod: number, selectedDevice?: string, drag?: DeviceDrag) {
  const { width, height, scale, screen } = robotViewport(canvas, project)
  if (width === 0 || height === 0) return
  const density = window.devicePixelRatio || 1
  canvas.width = Math.round(width * density)
  canvas.height = Math.round(height * density)
  const context = canvas.getContext('2d')
  if (!context) return
  context.setTransform(density, 0, 0, density, 0, 0)
  context.clearRect(0, 0, width, height)
  const { geometry, localization } = project.robot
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

  localization.pods.forEach((pod, index) => {
    const center = screen(pod)
    const active = index === selectedPod
    const podColor = active ? '#ffc97a' : '#b9a6ff'
    context.strokeStyle = podColor
    context.lineWidth = 1
    context.setLineDash([2, 4])
    stroke(origin, center)
    context.setLineDash([])
    context.save()
    context.translate(center.x, center.y)
    context.rotate(-pod.rollingDirection)
    const radius = Math.max(4, Math.abs(pod.diameter) * scale / 2)
    context.fillStyle = '#17212c'
    context.fillRect(-4, -radius, 8, radius * 2)
    context.lineWidth = active ? 2 : 1
    context.strokeRect(-4, -radius, 8, radius * 2)
    stroke({ x: 0, y: 0 }, { x: 0, y: -radius - 9 })
    stroke({ x: 0, y: -radius - 9 }, { x: -3, y: -radius - 5 })
    stroke({ x: 0, y: -radius - 9 }, { x: 3, y: -radius - 5 })
    context.restore()
    context.fillStyle = podColor
    context.textAlign = 'left'
    context.fillText(`O${index + 1}`, center.x + 9, center.y + 4)
  })
  ;(project.robot.devices ?? []).forEach((device, index) => {
    const mount = drag?.id === device.id ? { ...device.mount, x: drag.x, y: drag.y } : device.mount
    const center = screen(mount)
    const active = device.id === selectedDevice
    const deviceColor = active ? '#ffc97a' : device.enabled ? accent : muted
    context.fillStyle = '#17212c'
    context.strokeStyle = deviceColor
    context.lineWidth = active ? 2 : 1
    context.setLineDash(device.enabled ? [] : [3, 2])
    context.beginPath()
    if (device.kind === 'motor') context.arc(center.x, center.y, 7, 0, Math.PI * 2)
    else context.rect(center.x - 6, center.y - 6, 12, 12)
    context.fill()
    context.stroke()
    context.setLineDash([])
    const orientation = { x: -Math.sin(mount.heading), y: -Math.cos(mount.heading) }
    const tip = { x: center.x + orientation.x * 19, y: center.y + orientation.y * 19 }
    stroke(center, tip)
    stroke(tip, { x: tip.x - orientation.x * 5 - orientation.y * 3, y: tip.y - orientation.y * 5 + orientation.x * 3 })
    stroke(tip, { x: tip.x - orientation.x * 5 + orientation.y * 3, y: tip.y - orientation.y * 5 - orientation.x * 3 })
    context.fillStyle = deviceColor
    context.textAlign = 'left'
    context.font = '600 11px ui-monospace, monospace'
    context.fillText(`D${index + 1}`, center.x + 10, center.y + 4)
  })
}

function RobotDiagram({ project, motion, selectedPod, selectedDevice, onSelectDevice, onMoveDevice, placing, onPlaced }: {
  project: Project; motion: IdealMotion; selectedPod: number; selectedDevice?: string
  onSelectDevice: (id: string) => void; onMoveDevice: (id: string, point: Point) => void
  placing: boolean; onPlaced: () => void
}) {
  const canvas = useRef<HTMLCanvasElement>(null)
  const [drag, setDrag] = useState<DeviceDrag>()
  const pointer = (event: PointerEvent<HTMLCanvasElement>) => {
    const bounds = event.currentTarget.getBoundingClientRect()
    const { width, height, scale } = robotViewport(event.currentTarget, project)
    return { x: (height / 2 - event.clientY + bounds.top) / scale, y: (width / 2 - event.clientX + bounds.left) / scale }
  }
  useEffect(() => {
    const element = canvas.current
    if (!element) return
    const render = () => drawRobot(element, project, motion, selectedPod, selectedDevice, drag)
    const observer = new ResizeObserver(render)
    observer.observe(element)
    render()
    return () => observer.disconnect()
  }, [project, motion, selectedPod, selectedDevice, drag])
  return <canvas ref={canvas} className={`robot-diagram${placing ? ' device-placing' : ''}`} role="img"
    tabIndex={(project.robot.devices?.length ?? 0) > 0 ? 0 : undefined}
    aria-label="Top-down chassis with the designated front, pose origin, wheel positions, roller slopes, ideal wheel directions, odometry wheels and custom device placements"
    aria-describedby={project.robot.devices?.length ? 'device-diagram-help' : undefined}
    onPointerDown={event => {
      if (event.button !== 0) return
      const point = pointer(event)
      const { scale } = robotViewport(event.currentTarget, project)
      const devices = [...(project.robot.devices ?? [])].sort((a, b) => Number(b.id === selectedDevice) - Number(a.id === selectedDevice))
      const hit = placing ? devices.find(device => device.id === selectedDevice) : devices.find(device => Math.hypot(point.x - device.mount.x, point.y - device.mount.y) * scale < 14)
      if (!hit) return
      event.preventDefault()
      event.currentTarget.focus()
      event.currentTarget.setPointerCapture(event.pointerId)
      onSelectDevice(hit.id)
      const grab = placing ? { x: 0, y: 0 } : { x: hit.mount.x - point.x, y: hit.mount.y - point.y }
      setDrag({ id: hit.id, grab, ...(placing ? point : hit.mount) })
    }}
    onPointerMove={event => {
      if (drag) { const point = pointer(event); setDrag({ ...drag, x: point.x + drag.grab.x, y: point.y + drag.grab.y }) }
    }}
    onPointerUp={event => {
      if (!drag) return
      const point = pointer(event)
      if (Number.isFinite(point.x) && Number.isFinite(point.y)) onMoveDevice(drag.id, { x: point.x + drag.grab.x, y: point.y + drag.grab.y })
      setDrag(undefined)
      onPlaced()
      event.currentTarget.releasePointerCapture(event.pointerId)
    }}
    onPointerCancel={() => { setDrag(undefined); onPlaced() }}
    onKeyDown={event => {
      const device = project.robot.devices?.find(device => device.id === selectedDevice)
      const directions: Record<string, Point> = { ArrowUp: { x: 1, y: 0 }, ArrowDown: { x: -1, y: 0 }, ArrowLeft: { x: 0, y: 1 }, ArrowRight: { x: 0, y: -1 } }
      if (device && directions[event.key]) {
        event.preventDefault()
        const step = event.shiftKey ? 1 : 0.25
        onMoveDevice(device.id, { x: device.mount.x + directions[event.key].x * step, y: device.mount.y + directions[event.key].y * step })
      }
      if (event.key === 'Escape') { setDrag(undefined); onPlaced() }
    }} />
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
  const [selectedPod, setSelectedPod] = useState(0)
  const [selectedDeviceId, setSelectedDeviceId] = useState<string>()
  const [placingDevice, setPlacingDevice] = useState(false)
  const selectedDevice = project.robot.devices?.find(device => device.id === selectedDeviceId) ?? project.robot.devices?.[0]
  const { robot, ui, calibration, limits } = project
  const { geometry, imu, drive, localization } = robot
  const dimensions = physicalDriveDimensions(geometry)
  const wheel = geometry.wheels[wheelRole]
  const motor = drive.motors[wheelRole]
  const wheelCounts = countsPerWheelRevolution(motor.encoder)
  const idealSigns = idealWheelSigns(project, motion)
  const status = calibrationStatus(project)
  const isPedro = project.exportTarget === 'pedro-3.0'
  const usesDriveScales = !isPedro || localization.type === 'drive-encoders'
  const podIndex = Math.min(selectedPod, Math.max(0, localization.pods.length - 1))
  const pod = localization.pods[podIndex]
  const podScale = pod ? trackingWheelInPerTick(pod) : null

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

  const updatePod = (mutate: (wheel: TrackingPod) => void) => onChange(draft => {
    const wheel = draft.robot.localization.pods[podIndex]
    mutate(wheel)
    wheel.signedOffset = trackingWheelOffset(wheel, draft.robot.geometry.poseOrigin)
  })
  const addPod = () => {
    const index = localization.pods.length
    onChange(draft => {
      const names = new Set([
        ...WHEEL_ROLES.map(role => draft.robot.drive.motors[role].name),
        draft.robot.imu.name,
        ...draft.robot.localization.pods.map(wheel => wheel.name),
      ])
      let number = 1
      while (names.has(`odometry${number}`)) number++
      const origin = draft.robot.geometry.poseOrigin
      const parallel = index % 2 === 0
      const offsetMagnitude = 3 * (Math.floor(index / 4) + 1)
      const offset = index % 4 < 2 ? -offsetMagnitude : offsetMagnitude
      const wheel: TrackingPod = {
        name: `odometry${number}`,
        x: origin.x + (parallel ? 0 : offset),
        y: origin.y + (parallel ? offset : 0),
        rollingDirection: parallel ? 0 : Math.PI / 2,
        direction: 1,
        diameter: 2,
        countsPerRevolution: null,
        signedOffset: 0,
      }
      wheel.signedOffset = trackingWheelOffset(wheel, origin)
      draft.robot.localization.pods.push(wheel)
    })
    setSelectedPod(index)
  }

  return <section className="panel robot-inspector" aria-labelledby="robot-inspector-title">
    <div className="robot-inspector-header">
      <h2 id="robot-inspector-title">Robot configuration</h2>
      <span className="muted">4-wheel mecanum</span>
    </div>
    <div className="robot-stage">
      <RobotDiagram project={project} motion={motion} selectedPod={podIndex} selectedDevice={selectedDevice?.id}
        placing={placingDevice} onPlaced={() => setPlacingDevice(false)} onSelectDevice={setSelectedDeviceId}
        onMoveDevice={(id, point) => onChange(draft => {
          const device = draft.robot.devices?.find(device => device.id === id)
          if (device) device.mount = { ...device.mount, x: Math.round(point.x * 100) / 100, y: Math.round(point.y * 100) / 100 }
        })} />
      {!!project.robot.devices?.length && <p className="device-diagram-help" id="device-diagram-help">Drag a D marker to place a device. With the diagram focused, arrow keys move the selected device ¼ inch; Shift moves 1 inch.</p>}
      <div className="robot-motion" role="group" aria-label="Ideal motion">
        {motions.map(([id, label]) =>
          <button className="button" type="button" key={id} aria-pressed={id === motion} onClick={() => setMotion(id)}>{label}</button>)}
      </div>
      <table className="robot-signs" aria-label="Ideal wheel and encoder signs">
        <thead><tr><th scope="col">Ideal signs</th>{WHEEL_ROLES.map(role => <th scope="col" key={role}>{wheelLabels[role]}</th>)}</tr></thead>
        <tbody>
          {([
            ['Wheel travel', 'wheel'], ['Motor output', 'motor'], ['SDK encoder', 'sdkEncoder'],
            [localization.type === 'drive-encoders' ? 'Localizer encoder' : 'Corrected drive encoder', 'encoder'],
          ] as const).map(([label, key]) => <tr key={key}><th scope="row">{label}</th>
            {WHEEL_ROLES.map(role => <td key={role}>{sign(idealSigns[role][key])}</td>)}</tr>)}
        </tbody>
      </table>
    </div>

    <DeviceInspector project={project} selectedId={selectedDevice?.id} onSelect={id => { setSelectedDeviceId(id); setPlacingDevice(false) }}
      onChange={onChange} placing={placingDevice} onPlace={() => {
        setPlacingDevice(value => !value)
        document.querySelector<HTMLCanvasElement>('.robot-diagram')?.scrollIntoView({ block: 'center', behavior: 'smooth' })
      }} />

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

    <details open className="odometry-editor">
      <summary>Odometry wheels</summary>
      <label className="field"><span>Localization</span>
        <select value={localization.type} onChange={event => {
          const type = event.currentTarget.value as typeof localization.type
          onChange(draft => { draft.robot.localization.type = type })
        }}>
          <option value="drive-encoders">Drive encoders and IMU</option>
          <option value="tracking-wheels">Tracking wheels and IMU</option>
          {localization.type === 'two-pod' && <option value="two-pod">Two wheels and IMU</option>}
        </select>
      </label>
      <p className="muted robot-note">Place two or more tracking wheels with nonparallel rolling directions. IMU rotation and each wheel’s position are used to compensate for its offset automatically.</p>
      <div className="robot-pod-toolbar">
        <button type="button" className="button" onClick={addPod}>Add odometry wheel</button>
        {pod && <button type="button" className="button" onClick={() => {
          onChange(draft => { draft.robot.localization.pods.splice(podIndex, 1) })
          setSelectedPod(Math.max(0, podIndex - 1))
        }}>Remove wheel</button>}
      </div>
      {localization.pods.length > 0 && <div className="robot-pod-select" role="group" aria-label="Odometry wheel to configure">
        {localization.pods.map((wheel, index) => <button key={index} type="button" className="button"
          aria-label={`Odometry wheel ${index + 1}`} aria-pressed={index === podIndex}
          onClick={() => setSelectedPod(index)} title={wheel.name}>O{index + 1}</button>)}
      </div>}
      {pod && <>
        <div className="robot-fields" key={`pod-${podIndex}`}>
          <label className="field robot-wide"><span>Odometry hardware-map name</span>
            <input value={pod.name} onChange={event => {
              const name = event.currentTarget.value
              updatePod(wheel => { wheel.name = name })
            }} />
          </label>
          {distanceField('Odometry offset x', pod.x - geometry.poseOrigin.x,
            value => updatePod(wheel => { wheel.x = geometry.poseOrigin.x + value }))}
          {distanceField('Odometry offset y', pod.y - geometry.poseOrigin.y,
            value => updatePod(wheel => { wheel.y = geometry.poseOrigin.y + value }))}
          <NumberEditor label={`Odometry rolling direction (${ui.angleUnit})`} value={toAngle(pod.rollingDirection)}
            onValueChange={value => updatePod(wheel => { wheel.rollingDirection = fromAngle(value) })} />
          {distanceField('Odometry diameter', pod.diameter,
            value => updatePod(wheel => { wheel.diameter = value }))}
          <NumberEditor label="Odometry counts per wheel rev" value={pod.countsPerRevolution}
            onValueChange={value => updatePod(wheel => { wheel.countsPerRevolution = value })}
            onClear={() => updatePod(wheel => { wheel.countsPerRevolution = null })} />
          <label className="field"><span>Odometry encoder direction</span>
            <select value={pod.direction} onChange={event => {
              const direction = event.currentTarget.value === '1' ? 1 : -1
              updatePod(wheel => { wheel.direction = direction })
            }}><option value={1}>Positive</option><option value={-1}>Negative</option></select>
          </label>
        </div>
        <div className="robot-metrics robot-pod-metrics">
          <div><span>Rotation offset ({ui.distanceUnit})</span>
            <strong data-testid="odometry-rotation-offset">{displayNumber(toDistance(trackingWheelOffset(pod, geometry.poseOrigin)))}</strong>
          </div>
          <div><span>Distance per tick ({ui.distanceUnit}/tick)</span>
            <strong>{podScale === null ? 'Unknown' : displayNumber(toDistance(podScale))}</strong>
          </div>
        </div>
        <p className="muted robot-note">Offsets are measured from the pose origin. +x is forward and +y is left. Rolling direction is counterclockwise from +x. Arrowheads show positive rolling travel.</p>
        <p className="muted robot-note">Enter decoded counts per wheel revolution, including gearing. Encoder direction is relative to SDK Forward counts. New wheels use a 2-inch diameter assumption and require an encoder count value.</p>
      </>}
      {localization.type === 'drive-encoders' && localization.pods.length > 0 &&
        <p className="robot-note warning">These wheels are stored in the model. Choose Tracking wheels and IMU to use them for localization.</p>}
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
      <summary>{isPedro ? 'Motion limits and drive scales' : 'Motion and calibration'} {usesDriveScales && <span className="robot-status">{status}</span>}</summary>
      <div className="robot-fields">
        {([
          ['maxWheelVel', 'Max wheel velocity', 's'],
          ['minProfileAccel', 'Min profile acceleration', 's²'],
          ['maxProfileAccel', 'Max profile acceleration', 's²'],
          ['maxAngVel', 'Max angular velocity', 's'],
          ['maxAngAccel', 'Max angular acceleration', 's²'],
        ] as const).filter(([key]) => !isPedro || key !== 'maxAngAccel').map(([key, label, time]) => {
          const angular = key === 'maxAngVel' || key === 'maxAngAccel'
          const unit = angular ? ui.angleUnit : ui.distanceUnit
          const fieldLabel = isPedro && key === 'maxWheelVel' ? 'Nominal path speed' : isPedro && angular ? `${label} (preview estimate)` : label
          return <NumberEditor key={key} label={`${fieldLabel} (${unit}/${time})`}
            value={angular ? toAngle(limits[key]) : toDistance(limits[key])} onValueChange={value => onChange(draft => {
              draft.limits[key] = angular ? fromAngle(value) : fromDistance(value)
            })} />
        })}
      </div>
      {isPedro && <p className="muted robot-note">Pedro controls actual motion from feedback. Angular limits set the playback estimate; they are not enforced by the robot follower.</p>}
      {usesDriveScales && <><h3>{isPedro ? 'Drive encoder scales' : 'Calibrated values'}</h3>
      <div className="robot-fields">
        {CALIBRATION_KEYS.filter(key => !isPedro || ['inPerTick','lateralInPerTick'].includes(key)).map(key => {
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
      </>}
    </details>
    {project.exportTarget === 'pedro-3.0' && <PedroSettings project={project} onChange={onChange} />}
  </section>
}

export default RobotInspector

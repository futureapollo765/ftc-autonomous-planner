import { useContext, useEffect, useRef, useState, type PointerEvent } from 'react'
import {
  acknowledgeCalibration, CALIBRATION_KEYS, calibrationStatus, updatePodEncoderSource, HUB_FACINGS, WHEEL_ROLES,
} from '../../../packages/project/index.ts'
import type { Point, Project, TrackingPod, WheelRole } from '../../../packages/project/index.ts'
import {
  countsPerWheelRevolution, displayAngle, displayDistance, idealWheelSigns, physicalDriveDimensions,
  storedAngle, storedDistance, trackingWheelInPerTick, trackingWheelOffset,
} from '../../../packages/geometry/index.ts'
import type { IdealMotion } from '../../../packages/geometry/index.ts'
import './robot-inspector.css'
import { PedroSetupProfilePanel, type usePedroSetupProfile } from './PedroSetupProfile.tsx'
import { PedroSettings } from './PedroSettings.tsx'
import { ActuatorGroupInspector } from './ActuatorGroupInspector.tsx'
import { DeviceInspector } from './DeviceInspector.tsx'
import { HardwareMap } from './HardwareMap.tsx'
import { NumberInput, SelectInput, TextInput, Toggle } from './fields.tsx'
import {
  CountBadge, describeIssue, IssueCallout, IssueContext, WHEEL_NAMES,
  type IssueTarget, type RobotSection,
} from './issues.tsx'

export type RobotFocus = IssueTarget & { nonce: number }

interface RobotInspectorProps {
  pedroSetup: ReturnType<typeof usePedroSetupProfile>
  project: Project
  onChange: (mutate: (draft: Project) => void) => void
  section: RobotSection
  onSectionChange: (section: RobotSection) => void
  focus?: RobotFocus
  onNotify: (message: string, kind?: 'success' | 'error' | 'info') => void
}

const wheelLabels: Record<WheelRole, string> = {
  frontLeft: 'FL', frontRight: 'FR', backLeft: 'BL', backRight: 'BR',
}
const motions = [
  ['forward', 'Forward'], ['strafe-left', 'Strafe left'], ['turn-counterclockwise', 'Turn counterclockwise'],
] as const

const SECTIONS: { id: RobotSection; label: string; hint: string }[] = [
  { id: 'hardware', label: 'Hardware', hint: 'Hardware-map names and mechanisms' },
  { id: 'drivetrain', label: 'Drivetrain', hint: 'Chassis, wheels and drive motors' },
  { id: 'localization', label: 'Localization', hint: 'IMU mounting and odometry wheels' },
  { id: 'tuning', label: 'Tuning', hint: 'Motion limits and calibration' },
]
const AREA_SECTION: Record<string, RobotSection> = {
  Hardware: 'hardware', Mechanisms: 'hardware', Drivetrain: 'drivetrain', Localization: 'localization', Tuning: 'tuning',
}

const displayNumber = (value: number) => Number(value.toPrecision(10)).toString()
const sign = (value: number) => value > 0 ? '+' : '−'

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
interface Highlight { section: RobotSection; wheel: WheelRole; pod: number; device?: string }

function drawRobot(canvas: HTMLCanvasElement, project: Project, motion: IdealMotion, highlight: Highlight, drag?: DeviceDrag) {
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
  const focus = color('--focus', '#ffc97a')
  const pod = color('--pod', '#b9a6ff')
  const wheelFill = color('--surface-sunken', '#121a21')
  const activeSection = highlight.section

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
  context.font = '600 11px IBM Plex Mono, ui-monospace, monospace'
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
    const selected = activeSection === 'drivetrain' && role === highlight.wheel
    context.fillStyle = wheelFill
    context.fillRect(wheelCenter.x - halfWidth, wheelCenter.y - halfLength, halfWidth * 2, halfLength * 2)
    context.strokeStyle = selected ? focus : ink
    context.lineWidth = selected ? 2.5 : 1.5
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
    if (activeSection === 'drivetrain') {
      const tipY = wheelCenter.y - signs[role].wheel * 12
      const baseY = wheelCenter.y + signs[role].wheel * 12
      const wingY = tipY + signs[role].wheel * 5
      context.strokeStyle = accent
      context.lineWidth = 1.5
      stroke({ x, y: baseY }, { x, y: tipY })
      stroke({ x, y: tipY }, { x: x - 4, y: wingY })
      stroke({ x, y: tipY }, { x: x + 4, y: wingY })
    }
    context.fillStyle = selected ? focus : ink
    context.textAlign = left ? 'right' : 'left'
    context.fillText(wheelLabels[role], x + (left ? -7 : 7), wheelCenter.y + 4)
  }

  const podsActive = localization.type !== 'drive-encoders'
  localization.pods.forEach((item, index) => {
    const center = screen(item)
    const active = activeSection === 'localization' && index === highlight.pod
    const podColor = active ? focus : podsActive || activeSection === 'localization' ? pod : muted
    context.globalAlpha = podsActive || activeSection === 'localization' ? 1 : 0.55
    context.strokeStyle = podColor
    context.lineWidth = 1
    context.setLineDash([2, 4])
    stroke(origin, center)
    context.setLineDash([])
    context.save()
    context.translate(center.x, center.y)
    context.rotate(-item.rollingDirection)
    const radius = Math.max(4, Math.abs(item.diameter) * scale / 2)
    context.fillStyle = wheelFill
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
    context.globalAlpha = 1
  })
  ;(project.robot.devices ?? []).forEach((device, index) => {
    const mount = drag?.id === device.id ? { ...device.mount, x: drag.x, y: drag.y } : device.mount
    const center = screen(mount)
    const active = activeSection === 'hardware' && device.id === highlight.device
    const deviceColor = active ? focus : device.enabled ? accent : muted
    context.fillStyle = wheelFill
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
    context.fillText(`D${index + 1}`, center.x + 10, center.y + 4)
  })
}

type DiagramHit = { kind: 'device'; id: string } | { kind: 'wheel'; role: WheelRole } | { kind: 'pod'; index: number }

function RobotDiagram({ project, motion, highlight, onSelectDevice, onMoveDevice, onSelectWheel, onSelectPod, placing, onPlaced }: {
  project: Project; motion: IdealMotion; highlight: Highlight
  onSelectDevice: (id: string) => void; onMoveDevice: (id: string, point: Point) => void
  onSelectWheel: (role: WheelRole) => void; onSelectPod: (index: number) => void
  placing: boolean; onPlaced: () => void
}) {
  const canvas = useRef<HTMLCanvasElement>(null)
  const [drag, setDrag] = useState<DeviceDrag>()
  const [hover, setHover] = useState(false)
  const pointer = (event: PointerEvent<HTMLCanvasElement>) => {
    const bounds = event.currentTarget.getBoundingClientRect()
    const { width, height, scale } = robotViewport(event.currentTarget, project)
    return { x: (height / 2 - event.clientY + bounds.top) / scale, y: (width / 2 - event.clientX + bounds.left) / scale }
  }
  const hitTest = (point: Point, scale: number): DiagramHit | undefined => {
    const devices = [...(project.robot.devices ?? [])].sort((a, b) => Number(b.id === highlight.device) - Number(a.id === highlight.device))
    const device = devices.find(item => Math.hypot(point.x - item.mount.x, point.y - item.mount.y) * scale < 14)
    if (device) return { kind: 'device', id: device.id }
    const podIndex = project.robot.localization.pods.findIndex(pod =>
      Math.hypot(point.x - pod.x, point.y - pod.y) * scale < Math.max(10, Math.abs(pod.diameter) * scale / 2 + 4))
    if (podIndex >= 0) return { kind: 'pod', index: podIndex }
    const role = WHEEL_ROLES.find(item => {
      const wheel = project.robot.geometry.wheels[item]
      return Math.abs(point.x - wheel.x) * scale < Math.max(8, wheel.diameter * scale / 2 + 3)
        && Math.abs(point.y - wheel.y) * scale < 14
    })
    return role ? { kind: 'wheel', role } : undefined
  }
  useEffect(() => {
    const element = canvas.current
    if (!element) return
    const render = () => drawRobot(element, project, motion, highlight, drag)
    const observer = new ResizeObserver(render)
    observer.observe(element)
    render()
    return () => observer.disconnect()
  }, [project, motion, highlight.section, highlight.wheel, highlight.pod, highlight.device, drag])
  const hasDevices = (project.robot.devices?.length ?? 0) > 0
  return <canvas ref={canvas} className={`robot-diagram${placing ? ' device-placing' : ''}${hover && !placing ? ' hovering' : ''}`} role="img"
    tabIndex={hasDevices ? 0 : undefined}
    aria-label="Top-down chassis with the designated front, pose origin, wheel positions, roller slopes, ideal wheel directions, odometry wheels and custom device placements"
    aria-describedby="device-diagram-help"
    onPointerDown={event => {
      if (event.button !== 0) return
      const point = pointer(event)
      const { scale } = robotViewport(event.currentTarget, project)
      if (placing) {
        if (!highlight.device) return
        event.preventDefault()
        event.currentTarget.focus()
        event.currentTarget.setPointerCapture(event.pointerId)
        setDrag({ id: highlight.device, grab: { x: 0, y: 0 }, ...point })
        return
      }
      const hit = hitTest(point, scale)
      if (!hit) return
      if (hit.kind === 'wheel') { onSelectWheel(hit.role); return }
      if (hit.kind === 'pod') { onSelectPod(hit.index); return }
      const device = project.robot.devices!.find(item => item.id === hit.id)!
      event.preventDefault()
      event.currentTarget.focus()
      event.currentTarget.setPointerCapture(event.pointerId)
      onSelectDevice(device.id)
      setDrag({ id: device.id, grab: { x: device.mount.x - point.x, y: device.mount.y - point.y }, ...device.mount })
    }}
    onPointerMove={event => {
      const point = pointer(event)
      if (drag) { setDrag({ ...drag, x: point.x + drag.grab.x, y: point.y + drag.grab.y }); return }
      const next = !!hitTest(point, robotViewport(event.currentTarget, project).scale)
      if (next !== hover) setHover(next)
    }}
    onPointerLeave={() => setHover(false)}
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
      const device = project.robot.devices?.find(device => device.id === highlight.device)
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

export function RobotInspector({ project, pedroSetup, onChange, section, onSectionChange, focus, onNotify }: RobotInspectorProps) {
  const [motion, setMotion] = useState<IdealMotion>('forward')
  const [wheelRole, setWheelRole] = useState<WheelRole>('frontLeft')
  const [selectedPod, setSelectedPod] = useState(0)
  const [selectedDeviceId, setSelectedDeviceId] = useState<string>()
  const [placingDevice, setPlacingDevice] = useState(false)
  const allIssues = useContext(IssueContext)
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
  const wheelPath = `robot.geometry.wheels.${wheelRole}`
  const motorPath = `robot.drive.motors.${wheelRole}`
  const podPath = `robot.localization.pods.${podIndex}`

  // Issue navigation selects the matching wheel, odometry wheel or mechanism.
  useEffect(() => {
    if (!focus) return
    if (focus.wheel) setWheelRole(focus.wheel)
    if (focus.pod !== undefined) setSelectedPod(focus.pod)
    if (focus.deviceId) setSelectedDeviceId(focus.deviceId)
  }, [focus?.nonce])

  const sectionIssues = (id: RobotSection) => allIssues.filter(issue => AREA_SECTION[describeIssue(issue, project).area] === id)
  const issuesUnder = (prefix: string) => allIssues.filter(issue => issue.path === prefix || issue.path.startsWith(prefix + '.'))

  const toDistance = (value: number) => displayDistance(value, ui.distanceUnit)
  const fromDistance = (value: number) => storedDistance(value, ui.distanceUnit)
  const toAngle = (value: number) => displayAngle(value, ui.angleUnit)
  const fromAngle = (value: number) => storedAngle(value, ui.angleUnit)
  const distanceField = (label: string, value: number, setter: (value: number) => void, path?: string, hint?: string) =>
    <NumberInput label={`${label} (${ui.distanceUnit})`} value={toDistance(value)} path={path} hint={hint}
      onChange={value => setter(fromDistance(value))} />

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

  const goTo = (next: RobotSection) => { onSectionChange(next); setPlacingDevice(false) }
  const localizationLabel = localization.type === 'drive-encoders' ? 'drive encoders + IMU' : `${localization.pods.length} tracking wheels + IMU`

  const stage = <div className="robot-stage">
      <RobotDiagram project={project} motion={motion}
        highlight={{ section, wheel: wheelRole, pod: podIndex, device: selectedDevice?.id }}
        placing={placingDevice} onPlaced={() => setPlacingDevice(false)}
        onSelectDevice={id => { setSelectedDeviceId(id); if (section !== 'hardware') onSectionChange('hardware') }}
        onSelectWheel={role => { setWheelRole(role); onSectionChange('drivetrain') }}
        onSelectPod={index => { setSelectedPod(index); onSectionChange('localization') }}
        onMoveDevice={(id, point) => onChange(draft => {
          const device = draft.robot.devices?.find(device => device.id === id)
          if (device) device.mount = { ...device.mount, x: Math.round(point.x * 100) / 100, y: Math.round(point.y * 100) / 100 }
        })} />
      <p className="device-diagram-help" id="device-diagram-help">
        {placingDevice ? 'Click the chassis to place the selected mechanism. Esc cancels.'
          : section === 'drivetrain' ? 'Click a wheel to edit it. Arrows show ideal wheel travel for the selected motion.'
          : section === 'localization' ? 'Click an odometry wheel (O) to edit it. Arrowheads show positive rolling travel.'
          : project.robot.devices?.length ? 'Drag a D marker to place a mechanism. With the diagram focused, arrow keys move it ¼ inch; Shift moves 1 inch.'
          : 'Click a wheel or odometry wheel to edit it. Added mechanisms appear as D markers.'}
      </p>
      {section === 'localization' && <p className="robot-note">IMU mount · {imu.mountingMode === 'arbitrary'
        ? `Intrinsic ZYX (${imu.rotationDegrees?.z ?? '—'}°, ${imu.rotationDegrees?.y ?? '—'}°, ${imu.rotationDegrees?.x ?? '—'}°)`
        : `Logo ${imu.logoFacing.toLowerCase()}, USB ${imu.usbFacing.toLowerCase()}`} · {imu.orientationConfirmed ? 'physically confirmed' : 'unconfirmed'}</p>}
      {section === 'drivetrain' && <>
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
      </>}
    </div>

  return <section className="panel robot-inspector" aria-labelledby="robot-inspector-title">
    <div className="robot-inspector-header">
      <h2 id="robot-inspector-title">Robot configuration</h2>
      <span className="muted">4-wheel mecanum · {localizationLabel}</span>
    </div>
    <div className="subtabs" role="tablist" aria-label="Robot configuration sections">
      {SECTIONS.map(item => <button key={item.id} type="button" role="tab" aria-selected={section === item.id}
        className={section === item.id ? 'active' : ''} title={item.hint} onClick={() => goTo(item.id)}>
        <span>{item.label}</span><CountBadge issues={sectionIssues(item.id)} label={item.label} />
      </button>)}
    </div>

    {(section === 'drivetrain' || section === 'localization') && stage}

    {section === 'hardware' && <>
      {isPedro && <PedroSetupProfilePanel setup={pedroSetup} />}
      <HardwareMap project={project} onChange={onChange} onNotify={onNotify}
        onOpenWheel={role => { setWheelRole(role); goTo('drivetrain') }}
        onOpenImu={() => goTo('localization')}
        onOpenPod={index => { setSelectedPod(index); goTo('localization') }}
        onOpenDevice={id => {
          setSelectedDeviceId(id)
          requestAnimationFrame(() => document.querySelector('.device-settings')?.scrollIntoView({ block: 'start', behavior: 'smooth' }))
        }} />
      {stage}
      <DeviceInspector project={project} selectedId={selectedDevice?.id} onSelect={id => { setSelectedDeviceId(id); setPlacingDevice(false) }}
        onChange={onChange} placing={placingDevice} onPlace={() => {
          setPlacingDevice(value => !value)
          document.querySelector<HTMLCanvasElement>('.robot-diagram')?.scrollIntoView({ block: 'center', behavior: 'smooth' })
        }} />
      <ActuatorGroupInspector project={project} onChange={onChange} />
    </>}

    {section === 'drivetrain' && <>
      <details open className="card" data-path="robot.geometry">
        <summary>Chassis and wheels <CountBadge issues={issuesUnder('robot.geometry').filter(issue => !issue.path.startsWith('robot.geometry.wheels.'))} /></summary>
        <IssueCallout paths={['robot.geometry.wheels', 'robot.geometry.poseOrigin']} />
        <div className="robot-fields">
          {distanceField('Body length', geometry.length, value => onChange(draft => { draft.robot.geometry.length = value }), 'robot.geometry.length')}
          {distanceField('Body width', geometry.width, value => onChange(draft => { draft.robot.geometry.width = value }), 'robot.geometry.width')}
          {distanceField('Pose origin x', geometry.poseOrigin.x,
            value => onChange(draft => setPoseOrigin(draft, { ...draft.robot.geometry.poseOrigin, x: value })))}
          {distanceField('Pose origin y', geometry.poseOrigin.y,
            value => onChange(draft => setPoseOrigin(draft, { ...draft.robot.geometry.poseOrigin, y: value })))}
          {distanceField('Wheelbase', dimensions.wheelbase, value => setDriveSpan('x', value), undefined, 'Front-to-back wheel spacing')}
          {distanceField('Physical track width', dimensions.trackWidth, value => setDriveSpan('y', value), undefined, 'Left-to-right wheel spacing')}
        </div>
        <button className="button robot-center" type="button" onClick={() => onChange(draft => setPoseOrigin(draft, dimensions.center))}>
          Center pose on drive
        </button>
      </details>

      <details open className="card">
        <summary>Wheel and motor</summary>
        <div className="robot-wheel-select" role="group" aria-label="Wheel to configure">
          {WHEEL_ROLES.map(role => <button className="button" key={role} type="button" aria-label={WHEEL_NAMES[role]}
            aria-pressed={role === wheelRole} onClick={() => setWheelRole(role)}>
            {wheelLabels[role]}<CountBadge issues={[...issuesUnder(`robot.geometry.wheels.${role}`), ...issuesUnder(`robot.drive.motors.${role}`)]} />
          </button>)}
        </div>
        <IssueCallout paths={['robot.drive.motors']} />
        <h3>{WHEEL_NAMES[wheelRole]} wheel</h3>
        <div className="robot-fields" key={wheelRole}>
          {distanceField('Wheel x', wheel.x, value => onChange(draft => { draft.robot.geometry.wheels[wheelRole].x = value }))}
          {distanceField('Wheel y', wheel.y, value => onChange(draft => { draft.robot.geometry.wheels[wheelRole].y = value }))}
          {distanceField('Wheel diameter', wheel.diameter,
            value => onChange(draft => { draft.robot.geometry.wheels[wheelRole].diameter = value }), `${wheelPath}.diameter`)}
          <SelectInput label="Top roller axle slope" value={wheel.roller} path={`${wheelPath}.roller`} onChange={value =>
            onChange(draft => { draft.robot.geometry.wheels[wheelRole].roller = value as typeof wheel.roller })}>
            <option value="positive">Positive (+dy/+dx)</option>
            <option value="negative">Negative (−dy/+dx)</option>
          </SelectInput>
        </div>
        <h3>{WHEEL_NAMES[wheelRole]} motor</h3>
        <div className="robot-fields" key={`motor-${wheelRole}`}>
          <TextInput label="Motor hardware-map name" value={motor.name} path={`${motorPath}.name`} mono wide
            onChange={value => onChange(draft => { draft.robot.drive.motors[wheelRole].name = value })} />
          <SelectInput label="Motor direction" value={motor.direction} onChange={value =>
            onChange(draft => { draft.robot.drive.motors[wheelRole].direction = value === '1' ? 1 : -1 })}>
            <option value={1}>Forward</option><option value={-1}>Reverse</option>
          </SelectInput>
          <SelectInput label="Encoder direction" value={motor.encoder.direction} hint="Relative to SDK Forward counts" onChange={value =>
            onChange(draft => { draft.robot.drive.motors[wheelRole].encoder.direction = value === '1' ? 1 : -1 })}>
            <option value={1}>Positive</option><option value={-1}>Negative</option>
          </SelectInput>
          <NumberInput label="Decoded counts per motor rev" value={motor.encoder.countsPerMotorRev} path={`${motorPath}.encoder.countsPerMotorRev`}
            onChange={value => onChange(draft => { draft.robot.drive.motors[wheelRole].encoder.countsPerMotorRev = value })}
            onClear={() => onChange(draft => { draft.robot.drive.motors[wheelRole].encoder.countsPerMotorRev = null })} />
          <NumberInput label="Motor revs per wheel rev" value={motor.encoder.motorRevolutionsPerWheelRevolution}
            path={`${motorPath}.encoder.motorRevolutionsPerWheelRevolution`} hint="Gear ratio, e.g. 19.2"
            onChange={value => onChange(draft => { draft.robot.drive.motors[wheelRole].encoder.motorRevolutionsPerWheelRevolution = value })}
            onClear={() => onChange(draft => { draft.robot.drive.motors[wheelRole].encoder.motorRevolutionsPerWheelRevolution = null })} />
        </div>
        <div className="robot-metrics" data-path={`${motorPath}.encoder`}><div><span>Decoded counts per wheel rev</span>
          <strong>{wheelCounts !== null && Number.isFinite(wheelCounts) ? displayNumber(wheelCounts) : 'Unknown'}</strong>
        </div><div><span>Encoder source</span><strong>Drive motor</strong></div></div>
        <IssueCallout paths={[`${motorPath}.encoder`]} />
        <p className="muted robot-note">Counts use the encoder’s decoded ticks per motor shaft revolution.</p>
        <h3>Wiring notes</h3>
        <div className="robot-fields" key={`wiring-${wheelRole}`}>
          <TextInput label="Hub label" value={motor.hub ?? ''} placeholder="e.g. Control Hub"
            onChange={value => onChange(draft => { draft.robot.drive.motors[wheelRole].hub = value || undefined })} />
          <NumberInput label="Hub motor port" value={motor.port ?? null} path={`${motorPath}.port`}
            onChange={value => onChange(draft => { draft.robot.drive.motors[wheelRole].port = value })}
            onClear={() => onChange(draft => { delete draft.robot.drive.motors[wheelRole].port })} />
        </div>
        <p className="muted robot-note">Hub labels and ports are notes for wiring; the exported code binds devices by hardware-map name.</p>
      </details>
    </>}

    {section === 'localization' && <>
      <details open className="card" data-path="robot.imu">
        <summary>IMU mounting <CountBadge issues={issuesUnder('robot.imu').filter(issue => issue.path !== 'robot.imu.name')} /></summary>
        <div className="robot-fields">
          <SelectInput label="IMU mounting mode" value={imu.mountingMode ?? 'cardinal'} onChange={value => onChange(draft => {
            const mount = draft.robot.imu
            mount.mountingMode = value === 'arbitrary' ? 'arbitrary' : 'cardinal'
            if (mount.mountingMode === 'arbitrary') mount.rotationDegrees ??= { z: 0, y: 0, x: 0 }
            mount.orientationConfirmed = false
          })}>
            <option value="cardinal">Cardinal directions</option><option value="arbitrary">Intrinsic ZYX angles</option>
          </SelectInput>
          {imu.mountingMode === 'arbitrary' ? (['z','y','x'] as const).map(axis =>
            <NumberInput key={axis} precise label={`IMU rotation ${axis.toUpperCase()} (°)`} value={imu.rotationDegrees?.[axis] ?? null}
              path="robot.imu.rotationDegrees" onChange={value => onChange(draft => {
                const mount = draft.robot.imu
                const rotation = mount.rotationDegrees ??= { z: 0, y: 0, x: 0 }
                rotation[axis] = value
                mount.orientationConfirmed = false
              })}/>)
          : ([['logoFacing', 'Logo faces'], ['usbFacing', 'USB ports face']] as const).map(([key, label]) =>
            <SelectInput key={key} label={label} value={imu[key]} path={`robot.imu.${key}`} onChange={value =>
              onChange(draft => { draft.robot.imu[key] = value as typeof imu[typeof key]; draft.robot.imu.orientationConfirmed = false })}>
              {HUB_FACINGS.map(facing => <option key={facing}>{facing}</option>)}
            </SelectInput>)}
        </div>
        <p className="muted robot-note">Before confirming this mount on the intended robot, check pitch and roll on a level surface and verify that counterclockwise rotation increases yaw.</p>
        <Toggle label="IMU mounting physically confirmed on this robot" checked={!!imu.orientationConfirmed}
          onChange={value => onChange(draft => { draft.robot.imu.orientationConfirmed = value })}/>
      </details>

      <details open className="card odometry-editor" data-path="robot.localization">
        <summary>Odometry wheels <CountBadge issues={issuesUnder('robot.localization')} /></summary>
        <SelectInput label="Localization" value={localization.type} onChange={value =>
          onChange(draft => { draft.robot.localization.type = value as typeof localization.type })}
          hint={localization.type === 'drive-encoders' ? 'Uses the four drive-motor encoders and the IMU.' : 'Uses the odometry wheels below and the IMU. Offsets are compensated automatically.'}>
          <option value="drive-encoders">Drive encoders and IMU</option>
          <option value="tracking-wheels">Tracking wheels and IMU</option>
          {localization.type === 'two-pod' && <option value="two-pod">Two wheels and IMU</option>}
        </SelectInput>
        {localization.type === 'drive-encoders' && localization.pods.length > 0 &&
          <p className="robot-note inline-note info">These wheels are saved but not used. Choose <b>Tracking wheels and IMU</b> to localize with them.</p>}
        <IssueCallout paths={['robot.localization.pods']} />
        <div className="robot-pod-toolbar">
          {localization.pods.length > 0 && <div className="robot-pod-select" role="group" aria-label="Odometry wheel to configure">
            {localization.pods.map((wheel, index) => <button key={index} type="button" className="button"
              aria-label={`Odometry wheel ${index + 1}`} aria-pressed={index === podIndex}
              onClick={() => setSelectedPod(index)} title={wheel.name}>O{index + 1}
              <CountBadge issues={issuesUnder(`robot.localization.pods.${index}`)} /></button>)}
          </div>}
          <button type="button" className="button" onClick={addPod}>Add odometry wheel</button>
        </div>
        {!pod && <p className="empty-state">No odometry wheels yet. Add two or more with different rolling directions to use tracking-wheel localization.</p>}
        {pod && <>
          <div className="robot-fields" key={`pod-${podIndex}`}>
            <TextInput label="Odometry pod name" value={pod.name} path={`${podPath}.name`} wide
              onChange={name => updatePod(wheel => { wheel.name = name })} />
            <TextInput label="Odometry hardware-map name" value={pod.encoderSource?.hardwareName ?? ''} path={`${podPath}.encoderSource.hardwareName`} mono wide
              placeholder={pod.name} hint="Defaults to the pod name. For a shared encoder socket, enter the motor’s configured name, hub and port."
              onChange={hardwareName => updatePod(wheel => updatePodEncoderSource(wheel, { hardwareName }))} />
            <TextInput label="Encoder source hub" value={pod.encoderSource?.hub ?? ''} path={`${podPath}.encoderSource.hub`}
              placeholder="e.g. Expansion Hub 2"
              onChange={hub => updatePod(wheel => updatePodEncoderSource(wheel, { hub }))}/>
            <NumberInput label="Passive encoder channel" value={pod.encoderSource?.channel ?? null} path={`${podPath}.encoderSource.channel`}
              onChange={channel => updatePod(wheel => updatePodEncoderSource(wheel, { channel }))}
              onClear={() => updatePod(wheel => updatePodEncoderSource(wheel, { channel: null }))}/>
            {distanceField('Odometry offset x', pod.x - geometry.poseOrigin.x,
              value => updatePod(wheel => { wheel.x = geometry.poseOrigin.x + value }), `${podPath}.signedOffset`)}
            {distanceField('Odometry offset y', pod.y - geometry.poseOrigin.y,
              value => updatePod(wheel => { wheel.y = geometry.poseOrigin.y + value }))}
            <NumberInput label={`Odometry rolling direction (${ui.angleUnit})`} value={toAngle(pod.rollingDirection)}
              hint="0 = forward, 90 = left"
              onChange={value => updatePod(wheel => { wheel.rollingDirection = fromAngle(value) })} />
            {distanceField('Odometry diameter', pod.diameter,
              value => updatePod(wheel => { wheel.diameter = value }), `${podPath}.diameter`)}
            <NumberInput label="Odometry counts per wheel rev" value={pod.countsPerRevolution} path={`${podPath}.countsPerRevolution`}
              hint="Use the pod’s decoded counts including gearing. The SDK motor type’s default count does not set the pod scale."
              onChange={value => updatePod(wheel => { wheel.countsPerRevolution = value })}
              onClear={() => updatePod(wheel => { wheel.countsPerRevolution = null })} />
            <SelectInput label="Odometry encoder direction" value={pod.direction} hint="Relative to SDK Forward counts" onChange={value =>
              updatePod(wheel => { wheel.direction = value === '1' ? 1 : -1 })}>
              <option value={1}>Positive</option><option value={-1}>Negative</option>
            </SelectInput>
          </div>
          <div className="robot-metrics robot-pod-metrics">
            <div><span>Rotation offset ({ui.distanceUnit})</span>
              <strong data-testid="odometry-rotation-offset">{displayNumber(toDistance(trackingWheelOffset(pod, geometry.poseOrigin)))}</strong>
            </div>
            <div><span>Distance per tick ({ui.distanceUnit}/tick)</span>
              <strong>{podScale === null ? 'Unknown' : displayNumber(toDistance(podScale))}</strong>
            </div>
          </div>
          <p className="muted robot-note">Offsets are measured from the pose origin: +x is forward and +y is left. Rolling direction is counterclockwise from +x.</p>
          <button type="button" className="button danger-text" onClick={() => {
            onChange(draft => { draft.robot.localization.pods.splice(podIndex, 1) })
            setSelectedPod(Math.max(0, podIndex - 1))
          }}>Remove wheel</button>
        </>}
      </details>
    </>}

    {section === 'tuning' && <>
      <details open className="card" data-path="limits">
        <summary>{isPedro ? 'Motion limits and drive scales' : 'Motion and calibration'} {usesDriveScales && <span className={`status-chip ${status}`}>{status}</span>}</summary>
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
            return <NumberInput key={key} label={`${fieldLabel} (${unit}/${time})`} path={`limits.${key}`}
              value={angular ? toAngle(limits[key]) : toDistance(limits[key])} onChange={value => onChange(draft => {
                draft.limits[key] = angular ? fromAngle(value) : fromDistance(value)
              })} />
          })}
        </div>
        {isPedro && <p className="muted robot-note">Pedro controls actual motion from feedback. Angular limits set the playback estimate; they are not enforced by the robot follower.</p>}
        {usesDriveScales && <div data-path="calibration"><h3>{isPedro ? 'Drive encoder scales' : 'Calibrated values'}</h3>
        <IssueCallout paths={['calibration', 'calibration.provenance', 'calibration.basis']} />
        <div className="robot-fields">
          {CALIBRATION_KEYS.filter(key => !isPedro || ['inPerTick', 'lateralInPerTick'].includes(key)).map(key => {
            const value = calibration[key]
            const hasDistance = key === 'inPerTick' || key === 'lateralInPerTick' || key === 'effectiveTrackWidth'
            const unit = hasDistance ? ` (${ui.distanceUnit}${key === 'effectiveTrackWidth' ? '' : '/tick'})` : ''
            const changeCalibration = (next: number | null) => onChange(draft => {
              draft.calibration[key] = next
              draft.calibration.provenance = 'unknown'
              draft.calibration.basis = null
            })
            return <NumberInput key={key} label={calibrationLabels[key] + unit} path={`calibration.${key}`}
              value={value !== null && hasDistance ? toDistance(value) : value}
              onChange={next => changeCalibration(hasDistance ? fromDistance(next) : next)}
              onClear={() => changeCalibration(null)} />
          })}
        </div>
        <div className="robot-calibration-actions">
          {(['assumed', 'measured'] as const).map(provenance => <button className="button" key={provenance} type="button"
            onClick={() => onChange(draft => { draft.calibration = acknowledgeCalibration(draft, provenance).calibration })}>
            Record as {provenance}
          </button>)}
        </div>
        <p className="muted robot-note">Editing a value marks calibration as unknown. Record it as <b>assumed</b> (example values) or <b>measured</b> (tuned on your robot).</p>
        </div>}
      </details>
      {isPedro && <PedroSettings project={project} onChange={onChange} />}
    </>}
  </section>
}

export default RobotInspector

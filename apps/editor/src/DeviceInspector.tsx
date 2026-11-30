import { useContext, useState } from 'react'
import type { Device, Project } from '../../../packages/project/index.ts'
import { createDevice, routeActionCount, validateDevices, type DevicePreset } from '../../../packages/project/devices.ts'
import { displayAngle, displayDistance, storedAngle, storedDistance } from '../../../packages/geometry/index.ts'
import { NumberInput, SelectInput, TextInput, Toggle } from './fields.tsx'
import { CountBadge, IssueContext, SeverityIcon, humanize } from './issues.tsx'

type Props = {
  project: Project
  selectedId?: string
  onSelect: (id: string | undefined) => void
  onChange: (mutate: (draft: Project) => void) => void
  placing: boolean
  onPlace: () => void
}

const PRESETS: { id: DevicePreset; label: string; icon: string; hint: string }[] = [
  { id: 'intake', label: 'Intake', icon: '⟲', hint: 'Motor run by power' },
  { id: 'flywheel', label: 'Flywheel', icon: '◎', hint: 'Motor run at a target RPM' },
  { id: 'servo', label: 'Servo', icon: '◐', hint: 'Positional servo, 0–1' },
  { id: 'continuous-servo', label: 'CR servo', icon: '↻', hint: 'Continuous-rotation servo run by power' },
  { id: 'motor', label: 'Motor', icon: '⚙', hint: 'Generic motor run by power' },
]

export const deviceKindLabel = (device: Device) => device.kind === 'servo' ? 'Positional servo'
  : device.kind === 'continuous-servo' ? 'Continuous servo'
  : device.mode === 'velocity' ? 'Motor · velocity' : 'Motor · power'

const deviceIcon = (device: Device) => device.kind === 'servo' ? '◐' : device.kind === 'continuous-servo' ? '↻' : device.mode === 'velocity' ? '◎' : '⚙'

type Update = (mutate: (device: Device) => void) => void

function MotorSettings({ device, update, path }: { device: Extract<Device, { kind: 'motor' }>; update: Update; path: string }) {
  return <>
    <div className="robot-fields">
      <SelectInput label="Motor control" value={device.mode} onChange={value =>
        update(item => { if (item.kind === 'motor') item.mode = value as typeof device.mode })}>
        <option value="power">Power</option><option value="velocity">Velocity (RPM)</option>
      </SelectInput>
      <SelectInput label="Zero-power behavior" value={device.zeroPowerBehavior} onChange={value =>
        update(item => { if (item.kind === 'motor') item.zeroPowerBehavior = value as typeof device.zeroPowerBehavior })}>
        <option value="BRAKE">Brake</option><option value="FLOAT">Float</option>
      </SelectInput>
      {device.mode === 'power' ? <NumberInput label="Maximum power" value={device.maxPower} path={`${path}.maxPower`} hint="0 to 1"
        onChange={value => update(item => { if (item.kind === 'motor') item.maxPower = value })} /> : <>
        <NumberInput label="Decoded counts per mechanism rev" value={device.countsPerRevolution} path={`${path}.countsPerRevolution`}
          hint="At the mechanism shaft, including gearing"
          onChange={value => update(item => { if (item.kind === 'motor') item.countsPerRevolution = value })}
          onClear={() => update(item => { if (item.kind === 'motor') item.countsPerRevolution = null })} />
        <NumberInput label="Maximum speed (RPM)" value={device.maxRpm} path={`${path}.maxRpm`}
          onChange={value => update(item => { if (item.kind === 'motor') item.maxRpm = value })}
          onClear={() => update(item => { if (item.kind === 'motor') item.maxRpm = null })} />
      </>}
    </div>
    {device.mode === 'velocity' && <>
      <label className="device-checkbox"><input type="checkbox" checked={device.velocityPidf !== null} onChange={event => {
        const enabled = event.currentTarget.checked
        update(item => { if (item.kind === 'motor') item.velocityPidf = enabled ? { p: 0, i: 0, d: 0, f: 0 } : null })
      }} />Use custom velocity PIDF</label>
      {device.velocityPidf ? <div className="robot-fields">{(['p', 'i', 'd', 'f'] as const).map(key =>
        <NumberInput key={key} label={`Velocity ${key.toUpperCase()}`} value={device.velocityPidf![key]} path={`${path}.velocityPidf.${key}`}
          onChange={value => update(item => { if (item.kind === 'motor' && item.velocityPidf) item.velocityPidf[key] = value })} />)}</div>
        : <p className="muted robot-note">Uses the Robot Controller’s default velocity coefficients. Enable custom PIDF only when you have tuned values.</p>}
    </>}
    <p className="muted robot-note">{device.mode === 'velocity' ? 'RPM may be negative to reverse rotation.' : 'Power ranges from −1 to 1.'} The motor stops when the route completes, on a Stop action, or on failure.</p>
  </>
}

function ServoSettings({ device, update, path }: { device: Extract<Device, { kind: 'servo' }>; update: Update; path: string }) {
  return <>
    <div className="robot-fields">
      <NumberInput label="Minimum position" value={device.minPosition} path={`${path}.minPosition`}
        onChange={value => update(item => { if (item.kind === 'servo') item.minPosition = value })} />
      <NumberInput label="Maximum position" value={device.maxPosition} path={`${path}.maxPosition`}
        onChange={value => update(item => { if (item.kind === 'servo') item.maxPosition = value })} />
    </div>
    <p className="muted robot-note">Positions are normalized 0–1. Limit the range to your mechanism’s measured travel.</p>
    <label className="device-checkbox"><input type="checkbox" checked={device.stopPosition !== null} onChange={event => {
      const enabled = event.currentTarget.checked
      update(item => { if (item.kind === 'servo') item.stopPosition = enabled ? item.minPosition : null })
    }} />Use stop position</label>
    {device.stopPosition !== null && <NumberInput label="Stop position" value={device.stopPosition} path={`${path}.stopPosition`}
      onChange={value => update(item => { if (item.kind === 'servo') item.stopPosition = value })} />}
    <p className="muted robot-note">{device.stopPosition === null
      ? 'Holds its last commanded position when the route ends. No position is commanded before Start.'
      : 'Returns to this position on a Stop action or when the route ends. Choose a position with safe mechanical clearance.'}</p>
  </>
}

export function DeviceInspector({ project, selectedId, onSelect, onChange, placing, onPlace }: Props) {
  const issues = useContext(IssueContext)
  const [confirmRemove, setConfirmRemove] = useState<string>()
  const devices = project.robot.devices ?? []
  const index = Math.max(0, devices.findIndex(item => item.id === selectedId))
  const device = devices[index]
  const path = `robot.devices.${index}`
  const update: Update = mutate => onChange(draft => {
    const item = draft.robot.devices?.find(item => item.id === device?.id)
    if (item) mutate(item)
  })
  const deviceIssues = (i: number) => issues.filter(issue => issue.path.startsWith(`robot.devices.${i}.`))
  // What would block export if this device were enabled now.
  const readiness = (i: number) => {
    const item = devices[i]
    if (!item || item.enabled) return []
    const trial = structuredClone(project)
    trial.robot.devices![i].enabled = true
    return validateDevices(trial).filter(issue => issue.path.startsWith(`robot.devices.${i}.`) && issue.severity === 'error')
  }
  const groupsUsingDevice = (project.robot.actuatorGroups ?? []).filter(group => group.members.some(member => member.deviceId === device?.id))
  const actionCount = device ? routeActionCount(project, device.id) : 0
  const references = actionCount + groupsUsingDevice.length
  const usage = [actionCount > 0 && `${actionCount} route action${actionCount === 1 ? '' : 's'}`,
    groupsUsingDevice.length > 0 && `${groupsUsingDevice.length} actuator group${groupsUsingDevice.length === 1 ? '' : 's'}`].filter(Boolean).join(' and ')
  const origin = project.robot.geometry.poseOrigin
  const todo = device ? readiness(index) : []

  return <section className="card device-inspector" aria-labelledby="mechanisms-title" data-path="robot.devices">
    <div className="card-head">
      <div>
        <h3 id="mechanisms-title">Mechanisms <span className="count">{devices.length}</span></h3>
        <p className="muted">Motors and servos for intakes, flywheels, feeders, claws and other mechanisms.</p>
      </div>
    </div>
    <div className="preset-grid" role="group" aria-label="Add a mechanism">
      {PRESETS.map(preset => <button key={preset.id} type="button" className="preset" title={preset.hint}
        aria-label={`Add ${preset.label.toLowerCase()}`} onClick={() => {
          const created = createDevice(project, preset.id)
          onChange(draft => { (draft.robot.devices ??= []).push(created) })
          onSelect(created.id)
        }}><span className="preset-icon" aria-hidden="true">{preset.icon}</span><span>+ {preset.label}</span></button>)}
    </div>
    {!devices.length && <p className="empty-state">No mechanisms yet. Add one above; it starts disabled so the route stays exportable while you configure it.</p>}
    {devices.length > 0 && <ul className="device-list" aria-label="Mechanisms">
      {devices.map((item, i) => {
        const found = deviceIssues(i)
        const errors = found.some(issue => issue.severity === 'error')
        const chip = errors ? ['error', 'Fix errors'] : !item.enabled ? (found.length || readiness(i).length ? ['warning', 'Needs setup'] : ['muted', 'Disabled']) : ['ok', 'Enabled']
        return <li key={item.id} className={`device-row${item.id === device?.id ? ' selected' : ''}`}>
          <button type="button" className="device-select" aria-pressed={item.id === device?.id} onClick={() => onSelect(item.id)}
            aria-label={`Configure device ${i + 1}: ${item.label || 'Unnamed'}`}>
            <span className="device-icon" aria-hidden="true">{deviceIcon(item)}</span>
            <span className="device-text">
              <span>D{i + 1} · {item.label || 'Unnamed'}</span>
              <small>{deviceKindLabel(item)} · <code>{item.hardwareName || 'no name'}</code></small>
            </span>
            <span className={`status-chip ${chip[0]}`}>{chip[1]}</span>
          </button>
          <Toggle label={`Enable ${item.label || `device ${i + 1}`}`} hideLabel checked={item.enabled}
            onChange={enabled => onChange(draft => { const target = draft.robot.devices?.[i]; if (target) target.enabled = enabled })} />
        </li>
      })}
    </ul>}

    {device && <div className="device-settings" key={device.id}>
      <div className="device-settings-head">
        <span className="device-icon large" aria-hidden="true">{deviceIcon(device)}</span>
        <div><strong>D{index + 1} · {device.label || 'Unnamed'}</strong><small>{deviceKindLabel(device)}</small></div>
        <CountBadge issues={deviceIssues(index)} />
      </div>

      <div className={`enable-panel ${device.enabled ? 'on' : todo.length ? 'todo' : 'ready'}`}>
        <Toggle label="Enable device" checked={device.enabled} onChange={enabled => update(item => { item.enabled = enabled })} />
        {device.enabled
          ? <p>Bound by name in the exported code. Outputs change only through route actions after Start.</p>
          : todo.length
            ? <><p>Disabled. Complete these before enabling:</p>
              <ul className="checklist">{todo.map((issue, i) => <li key={i}><SeverityIcon severity="warning" /><span><b>{humanize(issue.path.split('.')[3] ?? '')}</b> — {issue.message}</span></li>)}</ul></>
            : <p>Disabled but ready. Enable it to bind it in the exported code.</p>}
      </div>

      <h4>Identity</h4>
      <div className="robot-fields">
        <TextInput label="Device label" value={device.label} path={`${path}.label`} wide
          onChange={label => update(item => { item.label = label })} />
        <TextInput label="Device hardware-map name" value={device.hardwareName} path={`${path}.hardwareName`} wide mono
          placeholder="Enter configured device name" hint="Exactly as named in the Robot Controller configuration"
          onChange={name => update(item => { item.hardwareName = name })} />
        <TextInput label="Device hub label" value={device.hub ?? ''} placeholder="e.g. Expansion Hub 2"
          onChange={value => update(item => { item.hub = value || undefined })} />
        <NumberInput label={device.kind === 'motor' ? 'Device motor port' : 'Device servo port'} value={device.port ?? null} path={`${path}.port`}
          onChange={value => update(item => { item.port = value })} onClear={() => update(item => { delete item.port })} />
        <SelectInput label="Device direction" value={device.direction} onChange={value =>
          update(item => { item.direction = value === '1' ? 1 : -1 })}>
          <option value={1}>Forward</option><option value={-1}>Reverse</option>
        </SelectInput>
      </div>

      <h4>Control settings</h4>
      {device.kind === 'motor' && <MotorSettings device={device} update={update} path={path} />}
      {device.kind === 'servo' && <ServoSettings device={device} update={update} path={path} />}
      {device.kind === 'continuous-servo' && <>
        <NumberInput label="Maximum power" value={device.maxPower} path={`${path}.maxPower`} hint="0 to 1"
          onChange={value => update(item => { if (item.kind === 'continuous-servo') item.maxPower = value })} />
        <p className="muted robot-note">Power ranges from −1 to 1. The servo stops when the route completes, on a Stop action, or on failure.</p>
      </>}

      <h4>Placement on chassis</h4>
      <div className="robot-fields">
        {(['x', 'y'] as const).map(axis => <NumberInput key={axis} label={`Device offset ${axis} (${project.ui.distanceUnit})`}
          value={displayDistance(device.mount[axis] - origin[axis], project.ui.distanceUnit)}
          onChange={value => update(item => { item.mount[axis] = origin[axis] + storedDistance(value, project.ui.distanceUnit) })} />)}
        <NumberInput label={`Device orientation (${project.ui.angleUnit})`} value={displayAngle(device.mount.heading, project.ui.angleUnit)}
          onChange={value => update(item => { item.mount.heading = storedAngle(value, project.ui.angleUnit) })} />
      </div>
      <button type="button" className="button device-place" aria-pressed={placing} onClick={onPlace}>{placing ? 'Click chassis to place device' : 'Place device on chassis'}</button>
      <p className="muted robot-note">+x is forward; +y is left. Placement is a visual reference only and does not change actuator direction.</p>

      <div className="device-footer">
        <span className="muted">{references ? `Used by ${usage}` : 'Not used in the route yet'}</span>
        {confirmRemove === device.id
          ? <span className="confirm-remove">
              <span>{references ? `${groupsUsingDevice.length ? usage : `${actionCount} action${actionCount === 1 ? '' : 's'}`} will need a new device.` : 'Remove this mechanism?'}</span>
              <button type="button" className="button danger" onClick={() => {
                onChange(draft => { draft.robot.devices = draft.robot.devices?.filter(item => item.id !== device.id) })
                onSelect(devices.find(item => item.id !== device.id)?.id)
                setConfirmRemove(undefined)
              }}>Remove</button>
              <button type="button" className="button" onClick={() => setConfirmRemove(undefined)}>Cancel</button>
            </span>
          : <button type="button" className="button danger-text device-remove" onClick={() => references ? setConfirmRemove(device.id) : (
              onChange(draft => { draft.robot.devices = draft.robot.devices?.filter(item => item.id !== device.id) }),
              onSelect(devices.find(item => item.id !== device.id)?.id))}>Remove device</button>}
      </div>
    </div>}
  </section>
}

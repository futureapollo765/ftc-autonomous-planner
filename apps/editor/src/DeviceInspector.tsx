import { useState } from 'react'
import type { Device, Project } from '../../../packages/project/index.ts'
import { createDevice, type DevicePreset } from '../../../packages/project/devices.ts'
import { displayAngle, displayDistance, storedAngle, storedDistance } from '../../../packages/geometry/index.ts'

type Props = {
  project: Project
  selectedId?: string
  onSelect: (id: string | undefined) => void
  onChange: (mutate: (draft: Project) => void) => void
  placing: boolean
  onPlace: () => void
}

function DeviceNumber({ label, value, onChange, nullable = false }: {
  label: string; value: number | null; onChange: (value: number | null) => void; nullable?: boolean
}) {
  const [draft, setDraft] = useState<{ text: string; value: number | null } | null>(null)
  const current = draft && (draft.value === value || (draft.value !== null && value !== null &&
    Math.abs(draft.value - value) < 1e-12 * Math.max(1, Math.abs(value))))
  const formatted = value === null ? '' : Number(value.toPrecision(10))
  return <label className="field"><span>{label}</span><input type="number" inputMode="decimal" step="any"
    value={current ? draft.text : formatted} placeholder={nullable ? 'Unknown' : undefined}
    onFocus={() => setDraft({ text: String(formatted), value })} onBlur={() => setDraft(null)}
    onChange={event => {
      const { value: text, valueAsNumber: number, validity } = event.currentTarget
      const next = Number.isFinite(number) ? number : nullable && !text && !validity.badInput ? null : value
      setDraft({ text, value: next })
      if (Number.isFinite(number) || (nullable && !text && !validity.badInput)) onChange(next)
    }} /></label>
}

function MotorSettings({ device, update }: { device: Extract<Device, { kind: 'motor' }>; update: (mutate: (device: Device) => void) => void }) {
  return <>
    <div className="robot-fields">
      <label className="field"><span>Motor control</span><select value={device.mode} onChange={event => {
        const mode = event.currentTarget.value as typeof device.mode
        update(item => { if (item.kind === 'motor') item.mode = mode })
      }}><option value="power">Power</option><option value="velocity">Velocity (RPM)</option></select></label>
      <label className="field"><span>Zero-power behavior</span><select value={device.zeroPowerBehavior} onChange={event => {
        const behavior = event.currentTarget.value as typeof device.zeroPowerBehavior
        update(item => { if (item.kind === 'motor') item.zeroPowerBehavior = behavior })
      }}><option value="BRAKE">Brake</option><option value="FLOAT">Float</option></select></label>
      {device.mode === 'power' ? <DeviceNumber label="Maximum power" value={device.maxPower} onChange={value => {
        if (value !== null) update(item => { if (item.kind === 'motor') item.maxPower = value })
      }} /> : <>
        <DeviceNumber label="Decoded counts per mechanism rev" value={device.countsPerRevolution} nullable onChange={value => update(item => {
          if (item.kind === 'motor') item.countsPerRevolution = value
        })} />
        <DeviceNumber label="Maximum speed (RPM)" value={device.maxRpm} nullable onChange={value => update(item => {
          if (item.kind === 'motor') item.maxRpm = value
        })} />
      </>}
    </div>
    {device.mode === 'velocity' && <>
      <p className="muted robot-note">Counts refer to the mechanism shaft, including gearing. RPM commands use the motor encoder and the Robot Controller's velocity control.</p>
      <label className="device-checkbox"><input type="checkbox" checked={device.velocityPidf !== null} onChange={event => {
        const enabled = event.currentTarget.checked
        update(item => { if (item.kind === 'motor') item.velocityPidf = enabled ? { p: 0, i: 0, d: 0, f: 0 } : null })
      }} />Use custom velocity PIDF</label>
      {device.velocityPidf ? <div className="robot-fields">{(['p', 'i', 'd', 'f'] as const).map(key =>
        <DeviceNumber key={key} label={`Velocity ${key.toUpperCase()}`} value={device.velocityPidf![key]} onChange={value => {
          if (value !== null) update(item => { if (item.kind === 'motor' && item.velocityPidf) item.velocityPidf[key] = value })
        }} />)}</div> : <p className="muted robot-note">Uses the configured motor's controller coefficients. Enable custom PIDF only when you have tuned values.</p>}
    </>}
  </>
}

function ServoSettings({ device, update }: { device: Extract<Device, { kind: 'servo' }>; update: (mutate: (device: Device) => void) => void }) {
  return <>
    <div className="robot-fields">
      <DeviceNumber label="Minimum position" value={device.minPosition} onChange={value => {
        if (value !== null) update(item => { if (item.kind === 'servo') item.minPosition = value })
      }} />
      <DeviceNumber label="Maximum position" value={device.maxPosition} onChange={value => {
        if (value !== null) update(item => { if (item.kind === 'servo') item.maxPosition = value })
      }} />
    </div>
    <p className="muted robot-note">Positions are normalized from 0 to 1. Limit the range to your mechanism's measured travel.</p>
    <label className="device-checkbox"><input type="checkbox" checked={device.stopPosition !== null} onChange={event => {
      const enabled = event.currentTarget.checked
      update(item => { if (item.kind === 'servo') item.stopPosition = enabled ? item.minPosition : null })
    }} />Use stop position</label>
    {device.stopPosition !== null && <DeviceNumber label="Stop position" value={device.stopPosition} onChange={value => {
      if (value !== null) update(item => { if (item.kind === 'servo') item.stopPosition = value })
    }} />}
    <p className="muted robot-note">{device.stopPosition === null
      ? 'Holds its last commanded position when the route ends. No position is commanded before Start.'
      : 'Returns to this position on a Stop action or when the route ends, after Start. Choose a position with safe mechanical clearance.'}</p>
  </>
}

export function DeviceInspector({ project, selectedId, onSelect, onChange, placing, onPlace }: Props) {
  const [preset, setPreset] = useState<DevicePreset>('intake')
  const devices = project.robot.devices ?? []
  const device = devices.find(item => item.id === selectedId) ?? devices[0]
  const update = (mutate: (item: Device) => void) => onChange(draft => {
    const item = draft.robot.devices?.find(item => item.id === device?.id)
    if (item) mutate(item)
  })
  const references = device ? project.routine.steps.reduce((count,step)=>count + (step.type==='device' && step.deviceId===device.id ? 1 : 0)
    + ('x' in step ? (step.markers ?? []).filter(marker=>marker.deviceId===device.id).length : 0),0) : 0
  const origin = project.robot.geometry.poseOrigin
  return <details open className="device-inspector">
    <summary>Custom devices <span className="robot-status">{devices.length}</span></summary>
    <p className="muted robot-note">Add motors and servos for intakes, flywheels, feeders, claws, or other mechanisms. New devices stay disabled until configured.</p>
    <div className="device-add">
      <label className="field"><span>Device preset</span><select value={preset} onChange={event => setPreset(event.currentTarget.value as DevicePreset)}>
        <option value="intake">Intake</option><option value="flywheel">Flywheel</option><option value="servo">Positional servo</option>
        <option value="continuous-servo">Continuous servo</option><option value="motor">Custom motor</option>
      </select></label>
      <button type="button" onClick={() => {
        const created = createDevice(project, preset)
        onChange(draft => { (draft.robot.devices ??= []).push(created) })
        onSelect(created.id)
      }}>Add device</button>
    </div>
    {devices.length > 0 && <div className="device-list" role="group" aria-label="Device to configure">
      {devices.map((item, index) => <button type="button" key={item.id} aria-pressed={item.id === device?.id}
        onClick={() => onSelect(item.id)} aria-label={`Configure device ${index + 1}: ${item.label || 'Unnamed'}`}>
        <span>D{index + 1} · {item.label || 'Unnamed'}</span><small>{item.enabled ? 'Enabled' : 'Disabled'}</small>
      </button>)}
    </div>}
    {device && <div className="device-settings" key={device.id}>
      <div className="robot-fields">
        <label className="field robot-wide"><span>Device label</span><input value={device.label} onChange={event => {
          const label = event.currentTarget.value; update(item => { item.label = label })
        }} /></label>
        <label className="field robot-wide"><span>Device hardware-map name</span><input value={device.hardwareName} placeholder="Enter configured device name" onChange={event => {
          const name = event.currentTarget.value; update(item => { item.hardwareName = name })
        }} /></label>
        <label className="field"><span>Device direction</span><select value={device.direction} onChange={event => {
          const direction = event.currentTarget.value === '1' ? 1 : -1; update(item => { item.direction = direction })
        }}><option value={1}>Forward</option><option value={-1}>Reverse</option></select></label>
      </div>
      <label className="device-checkbox"><input type="checkbox" checked={device.enabled} onChange={event => {
        const enabled = event.currentTarget.checked; update(item => { item.enabled = enabled })
      }} />Enable device</label>
      <p className="robot-note muted">{device.enabled ? 'Enabled devices are bound by name in the exported robot code. Outputs change only through route actions after Start.' : 'Disabled devices remain in the model and are not connected by the exported code.'}</p>
      <h3>Placement on chassis</h3>
      <div className="robot-fields">
        {(['x', 'y'] as const).map(axis => <DeviceNumber key={axis} label={`Device offset ${axis} (${project.ui.distanceUnit})`}
          value={displayDistance(device.mount[axis] - origin[axis], project.ui.distanceUnit)} onChange={value => {
            if (value !== null) update(item => { item.mount[axis] = origin[axis] + storedDistance(value, project.ui.distanceUnit) })
          }} />)}
        <DeviceNumber label={`Device orientation (${project.ui.angleUnit})`} value={displayAngle(device.mount.heading, project.ui.angleUnit)} onChange={value => {
          if (value !== null) update(item => { item.mount.heading = storedAngle(value, project.ui.angleUnit) })
        }} />
      </div>
      <button type="button" className="device-place" aria-pressed={placing} onClick={onPlace}>{placing ? 'Click chassis to place device' : 'Place device on chassis'}</button>
      <p className="muted robot-note">Drag a D marker or use the fields. +x is forward; +y is left. Placement is a visual reference and does not change actuator direction.</p>
      <h3>Control settings</h3>
      {device.kind === 'motor' && <MotorSettings device={device} update={update} />}
      {device.kind === 'servo' && <ServoSettings device={device} update={update} />}
      {device.kind === 'continuous-servo' && <DeviceNumber label="Maximum power" value={device.maxPower} onChange={value => {
        if (value !== null) update(item => { if (item.kind === 'continuous-servo') item.maxPower = value })
      }} />}
      {device.kind !== 'servo' && <p className="muted robot-note">{device.kind === 'motor' && device.mode === 'velocity' ? 'RPM may be positive or negative to select rotation direction.' : 'Power ranges from −1 to 1.'} Motors and continuous servos stop at route completion, Stop, or failure.</p>}
      <p className="muted robot-note">{references} route action{references === 1 ? '' : 's'} use this device. Removing it leaves those actions to be reassigned or deleted.</p>
      <button type="button" className="device-remove" onClick={() => {
        onChange(draft => { draft.robot.devices = draft.robot.devices?.filter(item => item.id !== device.id) })
        onSelect(devices.find(item => item.id !== device.id)?.id)
      }}>Remove device</button>
    </div>}
  </details>
}

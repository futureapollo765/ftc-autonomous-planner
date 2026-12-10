import { useContext } from 'react'
import { updatePodEncoderSource, WHEEL_ROLES, type Project, type WheelRole } from '../../../packages/project/index.ts'
import { sharedMotorPod } from '../../../packages/project/devices.ts'
import { FieldMessage, IssueContext, SeverityIcon, WHEEL_NAMES } from './issues.tsx'

type Kind = 'Motor' | 'IMU' | 'Encoder' | 'Servo' | 'CR servo'

interface Row {
  key: string
  kind: Kind
  label: string
  detail?: string
  name: string
  fallbackName?: string
  path: string
  inactive?: boolean
  rename: (draft: Project, name: string) => void
  open: () => void
  openLabel: string
}

/** One table of every hardware-map binding: the names that must match the Robot Controller configuration. */
export function HardwareMap({ project, onChange, onNotify, onOpenWheel, onOpenImu, onOpenPod, onOpenDevice }: {
  project: Project
  onChange: (mutate: (draft: Project) => void) => void
  onNotify: (message: string, kind?: 'success' | 'error' | 'info') => void
  onOpenWheel: (role: WheelRole) => void
  onOpenImu: () => void
  onOpenPod: (index: number) => void
  onOpenDevice: (id: string) => void
}) {
  const issues = useContext(IssueContext)
  const { drive, imu, localization } = project.robot
  const devices = project.robot.devices ?? []
  const podsActive = localization.type !== 'drive-encoders'
  const rows: Row[] = [
    ...WHEEL_ROLES.map((role): Row => {
      const motor = drive.motors[role]
      return {
        key: role, kind: 'Motor', label: `${WHEEL_NAMES[role]} drive`, name: motor.name,
        detail: motor.hub || motor.port !== undefined ? [motor.hub, motor.port !== undefined ? `port ${motor.port}` : ''].filter(Boolean).join(' · ') : undefined,
        path: `robot.drive.motors.${role}.name`, rename: (draft, name) => { draft.robot.drive.motors[role].name = name },
        open: () => onOpenWheel(role), openLabel: `Open ${WHEEL_NAMES[role].toLowerCase()} wheel settings`,
      }
    }),
    {
      key: 'imu', kind: 'IMU', label: 'IMU', name: imu.name, detail: imu.mountingMode === 'arbitrary'
        ? `Intrinsic ZYX · ${imu.rotationDegrees?.z ?? '—'}°, ${imu.rotationDegrees?.y ?? '—'}°, ${imu.rotationDegrees?.x ?? '—'}°`
        : `Logo ${imu.logoFacing.toLowerCase()} · USB ${imu.usbFacing.toLowerCase()}`,
      path: 'robot.imu.name', rename: (draft, name) => { draft.robot.imu.name = name; draft.robot.imu.orientationConfirmed = false },
      open: onOpenImu, openLabel: 'Open IMU mounting settings',
    },
    ...localization.pods.map((pod, index): Row => ({
      key: `pod-${index}`, kind: 'Encoder', label: `Odometry O${index + 1} · ${pod.name}`, name: pod.encoderSource?.hardwareName ?? '', fallbackName: pod.name,
      detail: [pod.encoderSource?.hub, pod.encoderSource?.channel != null && `encoder ${pod.encoderSource.channel}`, !podsActive && 'Inactive'].filter(Boolean).join(' · '), inactive: !podsActive,
      path: `robot.localization.pods.${index}.${pod.encoderSource?.hardwareName !== undefined ? 'encoderSource.hardwareName' : 'name'}`,
      rename: (draft, hardwareName) => updatePodEncoderSource(draft.robot.localization.pods[index], { hardwareName }),
      open: () => onOpenPod(index), openLabel: `Open odometry wheel ${index + 1} settings`,
    })),
    ...devices.map((device, index): Row => {
      const pod = sharedMotorPod(project, device)
      return {
        key: device.id, kind: device.kind === 'servo' ? 'Servo' : device.kind === 'continuous-servo' ? 'CR servo' : 'Motor',
        label: `D${index + 1} · ${device.label || 'Unnamed'}`, name: device.hardwareName,
        detail: [device.hub, device.port !== undefined && `port ${device.port}`, pod && `Encoder for ${pod.name}`, !device.enabled && 'Disabled'].filter(Boolean).join(' · '), inactive: !device.enabled,
        path: `robot.devices.${index}.hardwareName`, rename: (draft, name) => { const item = draft.robot.devices?.[index]; if (item) item.hardwareName = name },
        open: () => onOpenDevice(device.id), openLabel: `Open ${device.label || 'device'} settings`,
      }
    }),
  ]
  const rowIssues = (path: string) => issues.filter(issue => issue.path === path)
    .sort((x, y) => Number(x.severity !== 'error') - Number(y.severity !== 'error'))
  const attention = rows.filter(row => rowIssues(row.path).length).length

  const copyList = async () => {
    const width = Math.max(...rows.map(row => row.kind.length))
    const text = [
      `# Robot Controller configuration — ${project.name}`,
      ...rows.filter(row => !row.inactive).map(row => `${row.kind.padEnd(width)}  ${row.name || row.fallbackName || '(unnamed)'}  # ${[row.label,row.detail].filter(Boolean).join(' · ')}`),
    ].join('\n')
    try {
      await navigator.clipboard.writeText(text)
      onNotify('Hardware list copied. Use it to check the active configuration on the Driver Station.', 'success')
    } catch {
      onNotify('The clipboard is unavailable in this browser. Select the names in the hardware map instead.', 'error')
    }
  }

  return <section className="card hardware-map" aria-labelledby="hardware-map-title">
    <div className="card-head">
      <div>
        <h3 id="hardware-map-title">Hardware map</h3>
        <p className="muted">Names must match the active Robot Controller configuration exactly, including case.</p>
      </div>
      <button type="button" className="button compact" onClick={copyList}>Copy list</button>
    </div>
    <div className={`hw-summary ${attention ? 'attention' : 'ok'}`} role="status">
      <SeverityIcon severity={attention ? (rows.some(row => rowIssues(row.path).some(issue => issue.severity === 'error')) ? 'error' : 'warning') : 'ok'} />
      {rows.length} devices · {attention ? `${attention} need${attention === 1 ? 's' : ''} attention` : 'all names valid'}
    </div>
    <ul className="hw-list">
      {rows.map(row => {
        const found = rowIssues(row.path)
        const state = found[0]?.severity ?? (row.inactive ? 'inactive' : 'ok')
        return <li key={row.key} className={`hw-row ${state}`} data-path={row.path}>
          <span className={`hw-kind kind-${row.kind.replace(' ', '-').toLowerCase()}`}>{row.kind}</span>
          <div className="hw-main">
            <span className="hw-label" title={row.label}>{row.label}</span>
            {row.detail && <small title={row.detail}>{row.detail}</small>}
          </div>
          <input className="mono" value={row.name} placeholder={row.fallbackName || 'not set'} spellCheck={false} autoComplete="off"
            aria-label={`${row.label} hardware-map name`} aria-invalid={found[0]?.severity === 'error' ? true : undefined}
            onChange={event => { const name = event.currentTarget.value; onChange(draft => row.rename(draft, name)) }} />
          <button type="button" className="icon-button" aria-label={row.openLabel} title={row.openLabel} onClick={row.open}>›</button>
          {found[0] && <div className="hw-message"><FieldMessage issue={found[0]} more={found.length - 1} /></div>}
        </li>
      })}
    </ul>
  </section>
}

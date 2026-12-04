import { createContext, useContext, type ReactNode } from 'react'
import type { Issue, Project, WheelRole } from '../../../packages/project/index.ts'

/** Sub-pages of the robot configuration tab. */
export type RobotSection = 'hardware' | 'drivetrain' | 'localization' | 'tuning'

/** Where in the editor an issue can be fixed. `path` matches a `data-path` attribute. */
export interface IssueTarget {
  tab?: 'route' | 'robot'
  section?: RobotSection
  step?: number
  markerId?: string
  wheel?: WheelRole
  pod?: number
  deviceId?: string
  path: string
}

export type IssueArea = 'Project' | 'Hardware' | 'Drivetrain' | 'Localization' | 'Mechanisms' | 'Tuning' | 'Route' | 'Field' | 'Preview'

export interface DescribedIssue extends Issue {
  area: IssueArea
  /** Human-readable place, e.g. "Front left drive motor". */
  location: string
  /** Human-readable setting, e.g. "Hardware name". */
  setting?: string
  target?: IssueTarget
}

export const AREA_ORDER: IssueArea[] = ['Project', 'Hardware', 'Mechanisms', 'Drivetrain', 'Localization', 'Tuning', 'Route', 'Field', 'Preview']

export const WHEEL_NAMES: Record<WheelRole, string> = {
  frontLeft: 'Front left', frontRight: 'Front right', backLeft: 'Back left', backRight: 'Back right',
}

const SETTINGS: Record<string, string> = {
  name: 'Hardware name', hardwareName: 'Hardware name', label: 'Label', id: 'Identifier',
  diameter: 'Diameter', roller: 'Roller slope', port: 'Hub port', hub: 'Hub label',
  encoder: 'Encoder counts', countsPerMotorRev: 'Counts per motor rev',
  motorRevolutionsPerWheelRevolution: 'Gear ratio', countsPerRevolution: 'Counts per revolution',
  signedOffset: 'Offset', usbFacing: 'USB direction', logoFacing: 'Logo direction',
  length: 'Body length', width: 'Width', height: 'Height', grid: 'Grid spacing',
  poseOrigin: 'Pose origin', wheels: 'Wheel layout', pods: 'Wheel layout',
  maxPower: 'Maximum power', maxRpm: 'Maximum speed', minPosition: 'Minimum position',
  maxPosition: 'Maximum position', stopPosition: 'Stop position', velocityPidf: 'Velocity PIDF',
  seconds: 'Duration', angle: 'Turn angle', endHeading: 'End heading',
  control1: 'Control point 1', control2: 'Control point 2', value: 'Command value',
  command: 'Command', deviceId: 'Device', progress: 'Position along move',
  provenance: 'Provenance', basis: 'Review status',
  inPerTick: 'Forward scale', lateralInPerTick: 'Lateral scale', effectiveTrackWidth: 'Effective track width',
  maxWheelVel: 'Max wheel velocity', minProfileAccel: 'Min profile acceleration',
  maxProfileAccel: 'Max profile acceleration', maxAngVel: 'Max angular velocity', maxAngAccel: 'Max angular acceleration',
}

/** "forwardLinearBrake" → "Forward linear brake" */
export function humanize(key: string): string {
  if (SETTINGS[key]) return SETTINGS[key]
  const words = key.replace(/([a-z0-9])([A-Z])/g, '$1 $2').toLowerCase()
  return words.charAt(0).toUpperCase() + words.slice(1)
}

const STEP_NAMES: Record<string, string> = {
  line: 'Straight move', spline: 'Spline', bezier: 'Bezier curve', turn: 'Turn', wait: 'Wait', device: 'Device action',
}

export function describeIssue(issue: Issue, project: Project): DescribedIssue {
  const parts = issue.path.split('.')
  const [root, group, a, b, ...rest] = parts
  const base = { ...issue }
  const target = (extra: Omit<IssueTarget, 'path'>): IssueTarget => ({ path: issue.path, ...extra })

  if (root === 'name') return { ...base, area: 'Project', location: 'Project name', target: target({}) }
  if (root === 'preview') return { ...base, area: 'Preview', location: 'Motion preview' }

  if (root === 'robot' && group === 'drive' && a === 'motors') {
    const role = b as WheelRole | undefined
    if (!role) return { ...base, area: 'Drivetrain', location: 'Drive encoders', target: target({ tab: 'robot', section: 'drivetrain' }) }
    const field = rest.at(-1) ?? 'encoder'
    const location = `${WHEEL_NAMES[role] ?? role} drive motor`
    if (field === 'name') return { ...base, area: 'Hardware', location, setting: 'Hardware name', target: target({ tab: 'robot', section: 'hardware', wheel: role }) }
    return { ...base, area: 'Drivetrain', location, setting: humanize(field), target: target({ tab: 'robot', section: 'drivetrain', wheel: role }) }
  }
  if (root === 'robot' && group === 'geometry') {
    if (a === 'wheels' && b) {
      const role = b as WheelRole
      return { ...base, area: 'Drivetrain', location: `${WHEEL_NAMES[role] ?? role} wheel`, setting: humanize(rest.at(-1) ?? 'wheels'),
        target: target({ tab: 'robot', section: 'drivetrain', wheel: role }) }
    }
    return { ...base, area: 'Drivetrain', location: 'Chassis', setting: humanize(a ?? 'length'), target: target({ tab: 'robot', section: 'drivetrain' }) }
  }
  if (root === 'robot' && group === 'imu') {
    if (a === 'name') return { ...base, area: 'Hardware', location: 'IMU', setting: 'Hardware name', target: target({ tab: 'robot', section: 'hardware' }) }
    return { ...base, area: 'Localization', location: 'IMU mounting', setting: humanize(a ?? ''), target: target({ tab: 'robot', section: 'localization' }) }
  }
  if (root === 'robot' && group === 'localization') {
    if (a === 'pods' && b !== undefined) {
      const index = Number(b)
      const field = rest.at(-1) ?? ''
      const location = `Odometry wheel O${index + 1}`
      if (field === 'name') return { ...base, area: 'Localization', location, setting: 'Pod name', target: target({ tab: 'robot', section: 'localization', pod: index }) }
      return { ...base, area: 'Localization', location, setting: field ? humanize(field) : undefined, target: target({ tab: 'robot', section: 'localization', pod: index }) }
    }
    return { ...base, area: 'Localization', location: 'Odometry wheels', target: target({ tab: 'robot', section: 'localization' }) }
  }
  if (root === 'robot' && group === 'actuatorGroups') {
    const actuator = project.robot.actuatorGroups?.[Number(a)]
    return { ...base, area: 'Mechanisms', location: actuator?.label || 'Actuator group', setting: humanize(rest.at(-1) ?? b ?? 'members'),
      target: target({ tab: 'robot', section: 'hardware' }) }
  }
  if (root === 'robot' && group === 'devices' && a !== undefined) {
    const index = Number(a)
    const device = project.robot.devices?.[index]
    const field = [b, ...rest].filter(Boolean).join('.')
    return { ...base, area: 'Mechanisms', location: `D${index + 1} · ${device?.label || 'Unnamed device'}`,
      setting: field ? humanize(b) + (rest.length ? ` ${rest.join(' ').toUpperCase()}` : '') : undefined,
      target: target({ tab: 'robot', section: 'hardware', deviceId: device?.id }) }
  }
  if (root === 'limits') return { ...base, area: 'Tuning', location: 'Motion limits', setting: group ? humanize(group) : undefined, target: target({ tab: 'robot', section: 'tuning' }) }
  if (root === 'calibration') return { ...base, area: 'Tuning', location: 'Drive calibration', setting: group ? humanize(group) : undefined, target: target({ tab: 'robot', section: 'tuning' }) }
  if (root === 'pedroCalibration') return { ...base, area: 'Tuning', location: 'Pedro tuning', setting: group ? humanize(group) : undefined, target: target({ tab: 'robot', section: 'tuning' }) }
  if (root === 'pedroRuntime') return { ...base, area: 'Tuning', location: 'Autonomous behavior', setting: group ? humanize(group) : undefined, target: target({ tab: 'robot', section: 'tuning' }) }
  if (root === 'field') return { ...base, area: 'Field', location: 'Field & display', setting: group ? humanize(group) : undefined, target: target({ tab: 'route' }) }
  if (root === 'routine') {
    if (group === 'start') return { ...base, area: 'Route', location: 'Starting pose', target: target({ tab: 'route', step: -1 }) }
    if (group === 'steps' && a !== undefined) {
      const index = Number(a)
      const step = project.routine.steps[index]
      const location = `Step ${index + 1} · ${step ? STEP_NAMES[step.type] ?? step.type : 'Step'}`
      if (b === 'markers' && rest[0] !== undefined) {
        const marker = step && 'x' in step ? step.markers?.[Number(rest[0])] : undefined
        const field = rest[1]
        return { ...base, area: 'Route', location: `Path action on step ${index + 1}`, setting: field ? humanize(field) : undefined,
          target: target({ tab: 'route', step: index, markerId: marker?.id }) }
      }
      return { ...base, area: 'Route', location, setting: b ? humanize(b) : undefined, target: target({ tab: 'route', step: index }) }
    }
  }
  return { ...base, area: 'Project', location: issue.path === 'project' ? 'Project file' : issue.path }
}

/** Errors first, then grouped by area in display order. */
export function sortIssues(issues: DescribedIssue[]): DescribedIssue[] {
  return [...issues].sort((x, y) =>
    Number(x.severity !== 'error') - Number(y.severity !== 'error') || AREA_ORDER.indexOf(x.area) - AREA_ORDER.indexOf(y.area))
}

export const IssueContext = createContext<Issue[]>([])

/** Issues whose path is exactly `path`, errors first. */
export function useIssuesAt(path?: string): Issue[] {
  const issues = useContext(IssueContext)
  if (!path) return []
  return issues.filter(issue => issue.path === path).sort((x, y) => Number(x.severity !== 'error') - Number(y.severity !== 'error'))
}

/** Issues whose path is `prefix` or below it. */
export function useIssuesUnder(prefix: string): Issue[] {
  const issues = useContext(IssueContext)
  return issues.filter(issue => issue.path === prefix || issue.path.startsWith(prefix + '.'))
}

export function issueCounts(issues: Issue[]) {
  let errors = 0, warnings = 0
  for (const issue of issues) issue.severity === 'error' ? errors++ : warnings++
  return { errors, warnings }
}

/** Props that wire a form control to the issue at `path`. */
export function fieldIssueProps(path: string | undefined, issues: Issue[]) {
  const issue = issues[0]
  return {
    className: `field${issue ? ` has-${issue.severity}` : ''}`,
    'data-path': path,
    invalid: issue?.severity === 'error' ? true : undefined,
    message: issue ? <FieldMessage issue={issue} more={issues.length - 1} /> : null,
  }
}

export function FieldMessage({ issue, more = 0 }: { issue: Issue; more?: number }) {
  return <small className={`field-message ${issue.severity}`} role={issue.severity === 'error' ? 'alert' : undefined}>
    <SeverityIcon severity={issue.severity} />
    <span>{issue.message}{more > 0 ? ` (+${more} more)` : ''}</span>
  </small>
}

export function SeverityIcon({ severity }: { severity: Issue['severity'] | 'ok' }) {
  return <span className={`severity-icon ${severity}`} aria-hidden="true">{severity === 'error' ? '!' : severity === 'warning' ? '▲' : '✓'}</span>
}

/** Lists issues attached to whole sections (not to one input), e.g. `routine.steps.2`. */
export function IssueCallout({ paths, title }: { paths: string[]; title?: ReactNode }) {
  const all = useContext(IssueContext)
  const issues = all.filter(issue => paths.includes(issue.path))
    .sort((x, y) => Number(x.severity !== 'error') - Number(y.severity !== 'error'))
  if (!issues.length) return null
  const severity = issues.some(issue => issue.severity === 'error') ? 'error' : 'warning'
  return <div className={`issue-callout ${severity}`} data-path={paths[0]} role={severity === 'error' ? 'alert' : 'note'}>
    {title && <strong>{title}</strong>}
    <ul>{issues.map((issue, index) => <li key={index}><SeverityIcon severity={issue.severity} />{issue.message}</li>)}</ul>
  </div>
}

export function CountBadge({ issues, label }: { issues: Issue[]; label?: string }) {
  const { errors, warnings } = issueCounts(issues)
  if (!errors && !warnings) return null
  const severity = errors ? 'error' : 'warning'
  const count = errors || warnings
  const text = `${count} ${errors ? 'error' : 'warning'}${count === 1 ? '' : 's'}`
  return <span className={`count-badge ${severity}`} title={label ? `${label}: ${text}` : text} aria-label={text}>{count}</span>
}

/** Scrolls to and briefly highlights the control for `path`, falling back to its nearest parent path. */
export function revealPath(path: string): boolean {
  const parts = path.split('.')
  for (let length = parts.length; length > 0; length--) {
    const candidate = parts.slice(0, length).join('.')
    const elements = [...document.querySelectorAll<HTMLElement>(`[data-path="${CSS.escape(candidate)}"]`)]
    const element = elements.find(item => item.getClientRects().length > 0) ?? elements[0]
    if (!element) continue
    let details = element.closest('details')
    while (details) { details.open = true; details = details.parentElement?.closest('details') ?? null }
    element.scrollIntoView({ block: 'center', behavior: 'smooth' })
    const control = element.matches('input,select,textarea,button') ? element : element.querySelector<HTMLElement>('input,select,textarea,button')
    control?.focus({ preventScroll: true })
    element.classList.remove('flash')
    void element.offsetWidth
    element.classList.add('flash')
    setTimeout(() => element.classList.remove('flash'), 1800)
    return true
  }
  return false
}

/** Readable text for thrown values; strips the "Error:" prefix that String(error) adds. */
export function errorText(error: unknown): string {
  if (error instanceof Error) return error.message
  return String(error)
}

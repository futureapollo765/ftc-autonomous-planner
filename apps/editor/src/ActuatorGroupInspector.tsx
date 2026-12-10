import { useState } from 'react'
import type { ActuatorGroup, Project } from '../../../packages/project/index.ts'
import { createActuatorGroup, newGroupMember, routeActionCount } from '../../../packages/project/devices.ts'
import { NumberInput, SelectInput, TextInput } from './fields.tsx'
import { IssueCallout } from './issues.tsx'

type Props = {
  project: Project
  onChange: (mutate: (project: Project) => void) => void
}

export function ActuatorGroupInspector({project, onChange}: Props) {
  const groups = project.robot.actuatorGroups ?? []
  const devices = project.robot.devices ?? []
  const eligible = devices.filter(device => device.enabled)
  const [confirm, setConfirm] = useState<string>()

  return <section className="card actuator-groups" data-path="robot.actuatorGroups" aria-label="Actuator groups">
    <div className="card-head inline">
      <h3>Actuator groups <span className="count">{groups.length}</span></h3>
      <button type="button" className="button compact" onClick={() => onChange(draft => {
        const group = createActuatorGroup(draft)
        const definitions = draft.robot.actuatorGroups ??= []
        definitions.push(group)
      })}>Add actuator group</button>
    </div>
    <p className="muted robot-note">Control motors and servos with a single route action. Power and velocity members use signed scales. Positional servos use two explicit endpoint positions.</p>
    {groups.map((group, index) => {
      const path = `robot.actuatorGroups.${index}`
      const update = (edit: (group: ActuatorGroup) => void) => onChange(draft => {
        const target = draft.robot.actuatorGroups?.[index]
        if (target) edit(target)
      })
      const available = eligible.filter(device => !group.members.some(member => member.deviceId === device.id))
      const remove = () => onChange(draft => { draft.robot.actuatorGroups?.splice(index, 1) })
      return <fieldset key={group.id} className="actuator-group" data-path={path}>
        <legend>{group.label || 'Actuator group'}</legend>
        <TextInput label="Group name" value={group.label} path={`${path}.label`}
          onChange={label => update(group => { group.label = label })} />
        <small className="muted">Java action ID <code>{group.id}</code></small>
        <div data-path={`${path}.members`}>
          <SelectInput label="Add group member" value="" onChange={deviceId => {
            const device = available.find(device => device.id === deviceId)
            if (device) update(group => { group.members.push(newGroupMember(device)) })
          }}>
            <option value="">{available.length ? 'Choose an enabled device…' : 'No additional eligible devices'}</option>
            {available.map(device => <option key={device.id} value={device.id}>{device.label} · {device.hardwareName}</option>)}
          </SelectInput>
          <IssueCallout paths={[`${path}.members`]} />
          {group.members.map((member, memberIndex) => {
            const memberPath = `${path}.members.${memberIndex}`
            const device = devices.find(device => device.id === member.deviceId)
            const label = device?.label || member.deviceId
            return <div key={`${member.deviceId}-${memberIndex}`} className="group-member" data-path={memberPath}>
              <div>
                <strong>{device?.label || member.deviceId}</strong>
                <small className="muted">{device?.hardwareName}</small>
                <IssueCallout paths={[`${memberPath}.deviceId`]} />
              </div>
              {'position' in member ? <>
                {(['negative', 'positive'] as const).map(key => <NumberInput key={key}
                  label={`${label} position at ${key === 'negative' ? '−100%' : '+100%'}`}
                  value={member.position[key]} path={`${memberPath}.position.${key}`}
                  onChange={value => update(group => { const item = group.members[memberIndex]; if ('position' in item) item.position[key] = value })}
                  onClear={() => update(group => { const item = group.members[memberIndex]; if ('position' in item) item.position[key] = null })} />)}
                {device?.kind === 'servo' && <small className="muted">Range {device.minPosition}–{device.maxPosition}. At zero input the servo goes to the midpoint.
                  {' '}Group stop {device.stopPosition === null ? 'holds the last position.' : `sets position ${device.stopPosition}.`}</small>}
              </> : <NumberInput label={`Output scale for ${label}`} value={member.scale}
                hint={member.command === 'velocity' ? 'Fraction of maximum RPM at full group input' : 'Fraction of maximum power at full group input'}
                path={`${memberPath}.scale`} onChange={scale => update(group => { const item = group.members[memberIndex]; if ('scale' in item) item.scale = scale })} />}
              <button type="button" className="button" aria-label={`Remove ${device?.label || member.deviceId} from group`}
                onClick={() => update(group => { group.members.splice(memberIndex, 1) })}>Remove</button>
            </div>
          })}
        </div>
        {confirm === group.id ?
          <div className="device-settings-head">Route actions referencing this group will need a new target.
            <button className="button danger" type="button" onClick={() => { remove(); setConfirm(undefined) }}>Confirm removal</button>
            <button className="button" type="button" onClick={() => setConfirm(undefined)}>Cancel</button>
          </div> :
          <button className="button danger-text" type="button" onClick={() => routeActionCount(project, group.id) ? setConfirm(group.id) : remove()}>Remove group</button>}
      </fieldset>
    })}
  </section>
}

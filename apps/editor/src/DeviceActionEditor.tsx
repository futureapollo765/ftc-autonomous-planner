import { useId, useState } from 'react';
import type { DeviceStep, Project } from '../../../packages/project/index.ts';
import { actionTargets, defaultDeviceCommand } from '../../../packages/project/devices.ts';
import { FieldLabel, SelectInput } from './fields.tsx';
import { fieldIssueProps, useIssuesAt } from './issues.tsx';

export function deviceActionSummary(step: DeviceStep, group = false): string {
  if (step.command === 'stop') return 'Stop';
  if (step.value === undefined) return 'Choose a target';
  const value = Number(step.value.toFixed(3));
  return step.command === 'power' ? `${Number((step.value * 100).toFixed(1))}% ${group ? 'input' : 'power'}`
    : step.command === 'velocity' ? `${value} RPM` : `Position ${value}`;
}

export function DeviceActionEditor({project,step,onChange,trigger='step',path}: {
  project:Project; step:DeviceStep; onChange:(step:DeviceStep)=>void; trigger?:'step'|'path';
  /** Issue path of this action, e.g. routine.steps.2 or routine.steps.0.markers.1 */
  path?:string;
}) {
  const devices = actionTargets(project);
  const device = devices.find(device => device.id === step.deviceId);
  const primary = device ? defaultDeviceCommand(device).command : step.command;
  const options = new Set([primary, ...(device?.kind !== 'servo' || device.stopPosition !== null ? ['stop' as const] : []), step.command]);
  const [draft,setDraft] = useState<{text:string;value:number|undefined}|null>(null);
  const valueId = useId();
  const valuePath = path ? `${path}.value` : undefined;
  const valueField = fieldIssueProps(valuePath, useIssuesAt(valuePath));
  const label = step.command === 'power' ? (device?.kind === 'group' ? 'Group input (%)' : 'Power (%)') : step.command === 'velocity' ? 'Target speed (RPM)' : 'Servo position (0–1)';
  const range = !device ? undefined : step.command === 'power' && device.kind !== 'servo' ? `Limit ±${Number((device.maxPower*100).toFixed(1))}%`
    : step.command === 'velocity' && device.kind === 'motor' ? (device.maxRpm === null ? 'Set a maximum RPM on the device' : `Limit ±${device.maxRpm} RPM`)
    : step.command === 'position' && device.kind === 'servo' ? `Range ${device.minPosition}–${device.maxPosition}` : undefined;
  const displayed = step.value === undefined ? '' : step.command === 'power' ? step.value * 100 : step.value;
  return <div className="device-action-editor">
    <div className="fields">
      <SelectInput label="Action device" value={step.deviceId} path={path ? `${path}.deviceId` : undefined} onChange={value=>{
        const next = devices.find(device=>device.id===value);
        if (next) onChange(defaultDeviceCommand(next));
      }}>
        {!device && <option value={step.deviceId}>Missing device</option>}
        {devices.map(device=><option key={device.id} value={device.id}>{device.label}{device.kind==='group'?' (group)':device.enabled?'':' (disabled)'}</option>)}
      </SelectInput>
      <SelectInput label="Device command" value={step.command} path={path ? `${path}.command` : undefined} onChange={value=>{
        const command = value as DeviceStep['command'];
        onChange(command === 'stop' ? {type:'device',deviceId:step.deviceId,command} :
          {type:'device',deviceId:step.deviceId,command,value:device ? defaultDeviceCommand(device).value : 0});
      }}>
        {[...options].map(command=><option key={command} value={command}>{
          {power:device?.kind === 'group' ? 'Set group input' : 'Set power',velocity:'Set speed',position:'Set position',stop:'Stop / stop position'}[command]
        }{command !== primary && command !== 'stop' ? ' (incompatible)' : ''}</option>)}
      </SelectInput>
      {step.command !== 'stop' && <div className={valueField.className} data-path={valuePath}>
        <label htmlFor={valueId}><FieldLabel text={label} /></label>
        <div className="field-body">
          <input id={valueId} type="number" step="any" aria-invalid={valueField.invalid}
            value={draft && draft.value===step.value ? draft.text : displayed}
            onBlur={()=>setDraft(null)} onChange={event=>{
              const input = event.target.valueAsNumber;
              const value = Number.isFinite(input) ? input / (step.command==='power'?100:1) : undefined;
              setDraft({text:event.target.value,value});
              if (value === undefined) { const {value:_,...withoutValue}=step; onChange(withoutValue); }
              else onChange({...step,value});
            }}/>
          {range && <small className="field-hint">{range}</small>}
          {valueField.message}
        </div>
      </div>}
    </div>
    <div className="action-notes">
      <p className="muted">{trigger==='path'
        ? 'Runs once as the robot passes this position, without interrupting the path. The setting stays active until another command or route completion.'
        : 'Runs after the preceding motion step finishes. The setting stays active during later moves and waits until another command or route completion. Sequence actions separate continuous path sections.'}</p>
      {step.command === 'velocity' && <p className="muted">{trigger==='path'?'Place this marker earlier to allow spin-up while driving.':'Add a Wait for spin-up.'} The preview does not measure whether the flywheel has reached its target.</p>}
      {device?.kind === 'servo' && <p className="muted">Servo commands do not wait for movement. {device.stopPosition===null?'At completion, the servo holds its last commanded position.':`At completion, the servo is commanded to ${device.stopPosition}.`}</p>}
    </div>
  </div>;
}

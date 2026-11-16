import { useState } from 'react';
import type { DeviceStep, Project } from '../../../packages/project/index.ts';
import { defaultDeviceCommand } from '../../../packages/project/devices.ts';

export function deviceActionSummary(step: DeviceStep): string {
  if (step.command === 'stop') return 'Stop';
  if (step.value === undefined) return 'Choose a target';
  const value = Number(step.value.toFixed(3));
  return step.command === 'power' ? `${Number((step.value * 100).toFixed(1))}% power`
    : step.command === 'velocity' ? `${value} RPM` : `Position ${value}`;
}

export function DeviceActionEditor({project,step,onChange,trigger='step'}: {
  project:Project; step:DeviceStep; onChange:(step:DeviceStep)=>void; trigger?:'step'|'path';
}) {
  const devices = project.robot.devices ?? [];
  const device = devices.find(device => device.id === step.deviceId);
  const primary = device ? defaultDeviceCommand(device).command : step.command;
  const options = new Set([primary, ...(device?.kind !== 'servo' || device.stopPosition !== null ? ['stop' as const] : []), step.command]);
  const [draft,setDraft] = useState<{text:string;value:number|undefined}|null>(null);
  const label = step.command === 'power' ? 'Power (%)' : step.command === 'velocity' ? 'Target speed (RPM)' : 'Servo position (0–1)';
  const displayed = step.value === undefined ? '' : step.command === 'power' ? step.value * 100 : step.value;
  return <div className="device-action-editor">
    <div className="fields">
      <label className="field">Action device<select value={step.deviceId} onChange={event=>{
        const next = devices.find(device=>device.id===event.target.value);
        if (next) onChange(defaultDeviceCommand(next));
      }}>
        {!device && <option value={step.deviceId}>Missing device</option>}
        {devices.map(device=><option key={device.id} value={device.id}>{device.label}{device.enabled?'':' (disabled)'}</option>)}
      </select></label>
      <label className="field">Device command<select value={step.command} onChange={event=>{
        const command = event.target.value as DeviceStep['command'];
        onChange(command === 'stop' ? {type:'device',deviceId:step.deviceId,command} :
          {type:'device',deviceId:step.deviceId,command,value:device ? defaultDeviceCommand(device).value : 0});
      }}>
        {[...options].map(command=><option key={command} value={command}>{
          {power:'Set power',velocity:'Set speed',position:'Set position',stop:'Stop / stop position'}[command]
        }{command !== primary && command !== 'stop' ? ' (incompatible)' : ''}</option>)}
      </select></label>
      {step.command !== 'stop' && <label className="field">{label}<input type="number" step="any"
        value={draft && draft.value===step.value ? draft.text : displayed}
        onBlur={()=>setDraft(null)} onChange={event=>{
          const input = event.target.valueAsNumber;
          const value = Number.isFinite(input) ? input / (step.command==='power'?100:1) : undefined;
          setDraft({text:event.target.value,value});
          if (value === undefined) { const {value:_,...withoutValue}=step; onChange(withoutValue); }
          else onChange({...step,value});
        }}/></label>}
    </div>
    <p className="muted">{trigger==='path'
      ? 'Runs once as the robot passes this position, without interrupting the path. The setting stays active until another command or route completion.'
      : 'Runs after the preceding motion step finishes. The setting stays active during later moves and waits until another command or route completion. Sequence actions separate continuous path sections.'}</p>
    {step.command === 'velocity' && <p className="muted">{trigger==='path'?'Place this marker earlier to allow spin-up while driving.':'Add a Wait for spin-up.'} The preview does not measure whether the flywheel has reached its target.</p>}
    {device?.kind === 'servo' && <p className="muted">Servo commands do not wait for movement. {device.stopPosition===null?'At completion, the servo holds its last commanded position.':`At completion, the servo is commanded to ${device.stopPosition}.`}</p>}
  </div>;
}

import type { CompilationResult } from '../../../packages/planning/index.ts';
import type { DeviceStep, Project } from '../../../packages/project/index.ts';
import { expandDeviceAction } from '../../../packages/project/devices.ts';
import { deviceActionSummary } from './DeviceActionEditor.tsx';

export function DevicePreview({project,result,time}:{project:Project;result?:CompilationResult;time:number}) {
  const devices = (project.robot.devices ?? []).filter(device=>device.enabled);
  if (!devices.length) return null;
  const latest = new Map<string,DeviceStep>();
  for (const event of result?.deviceEvents ?? []) {
    if (event.time > time) break;
    for (const action of expandDeviceAction(project, {type:'device', deviceId:event.deviceId, command:event.command, value:event.value}))
      latest.set(action.deviceId, action);
  }
  const finished = result && time >= result.duration;
  return <section className="device-preview" aria-label="Planned device commands">
    <h2>Planned device commands</h2>
    <p className="muted">Command state only · no hardware connection or mechanism physics</p>
    <ul>{devices.map(device=>{
      const action = latest.get(device.id);
      let description = !result ? 'Waiting for preview' : device.kind==='servo' ? 'Not commanded' : 'Stopped';
      if (result && action) description = action.command==='stop'
        ? device.kind==='servo' ? `Position ${device.stopPosition}` : 'Stopped'
        : deviceActionSummary(action);
      if (finished) {
        if (device.kind!=='servo') description='Stopped on completion';
        else if (device.stopPosition!==null) description=`Position ${device.stopPosition} on completion`;
      }
      return <li key={device.id} data-testid={`device-state-${device.id}`}><strong>{device.label}</strong><span>{description}</span></li>;
    })}</ul>
  </section>;
}

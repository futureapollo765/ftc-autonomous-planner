import type { DeviceStep, PathMarker, Project } from './schema.ts';
import { defaultDeviceCommand, type ActionTarget } from './devices.ts';

export function pathMarkers(project:Project): {stepIndex:number;marker:PathMarker}[] {
  return project.routine.steps.flatMap((step,stepIndex)=>'x' in step
    ? (step.markers ?? []).map(marker=>({stepIndex,marker})) : []);
}

export function createPathMarker(project:Project, device:ActionTarget, progress:number, action?:DeviceStep):PathMarker {
  const ids=new Set(pathMarkers(project).map(({marker})=>marker.id));
  let number=1;
  while(ids.has(`marker-${number}`))number++;
  const {type:_,...command}=action ?? defaultDeviceCommand(device);
  return {id:`marker-${number}`,progress,...command};
}

/** Keeps identity and command payload while moving an anchor, including across moves. */
export function movePathMarker(project:Project, markerId:string, toStepIndex:number, progress:number):boolean {
  const entry=pathMarkers(project).find(({marker})=>marker.id===markerId);
  const target=project.routine.steps[toStepIndex];
  if(!entry || !target || !('x' in target))return false;
  if(entry.stepIndex!==toStepIndex){
    const previous=project.routine.steps[entry.stepIndex];
    if('x' in previous)previous.markers=previous.markers?.filter(marker=>marker.id!==markerId);
    (target.markers ??= []).push(entry.marker);
  }
  entry.marker.progress=progress;
  return true;
}

export function updatePathMarkerCommand(marker:PathMarker, action:DeviceStep):void {
  marker.deviceId=action.deviceId;
  marker.command=action.command;
  if(action.value===undefined)delete marker.value;
  else marker.value=action.value;
}

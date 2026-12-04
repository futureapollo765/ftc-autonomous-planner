import { podHardwareName, WHEEL_ROLES, type ActuatorGroup, type Device, type DeviceStep, type Project } from './schema.ts';
import type { Issue } from './index.ts';

export type DevicePreset = 'intake' | 'flywheel' | 'motor' | 'servo' | 'continuous-servo';
export type ActionTarget = Device | (ActuatorGroup & {kind: 'group'; enabled: true; maxPower: 1});

export function actionTargets(project: Project): ActionTarget[] {
  return [...(project.robot.devices ?? []), ...(project.robot.actuatorGroups ?? []).map(group => ({
    ...group, kind: 'group' as const, enabled: true as const, maxPower: 1 as const,
  }))];
}

export function newGroupMember(device: Device): ActuatorGroup['members'][number] {
  if (device.kind === 'servo') return {deviceId: device.id, position: {negative:null, positive:null}};
  if (device.kind === 'motor' && device.mode === 'velocity') return {deviceId: device.id, scale:1, command:'velocity'};
  return {deviceId: device.id, scale:1};
}

export function routeActionCount(project: Project, id: string): number {
  return project.routine.steps.reduce((count, step) => count
    + (step.type === 'device' && step.deviceId === id ? 1 : 0)
    + ('x' in step ? (step.markers ?? []).filter(marker => marker.deviceId === id).length : 0), 0);
}

function availableId(project: Project, prefix: string): string {
  const ids = new Set([
    ...actionTargets(project).map(target => target.id),
    ...(project.robot.actuatorGroups ?? []).flatMap(group => group.members.map(member => member.deviceId)),
    ...project.routine.steps.flatMap(step => step.type === 'device' ? [step.deviceId] : []),
    ...project.routine.steps.flatMap(step => 'x' in step ? (step.markers ?? []).map(marker=>marker.deviceId) : []),
  ]);
  let index = 1;
  while (ids.has(`${prefix}-${index}`)) index++;
  return `${prefix}-${index}`;
}

export function createActuatorGroup(project: Project): ActuatorGroup {
  return {id: availableId(project, 'group'), label: 'Actuator group', members: []};
}

type GroupOutput =
  | {deviceId: string; command: 'power'|'velocity'; factor: number}
  | {deviceId: string; command: 'position'; negative: number; positive: number; holdOnStop: boolean};

/** Resolves normalized group input into the native command and units for each output. */
export function groupOutputs(project: Project, group: ActuatorGroup): GroupOutput[] {
  const devices = new Map((project.robot.devices ?? []).map(device => [device.id, device]));
  return group.members.flatMap<GroupOutput>(member => {
    const device = devices.get(member.deviceId);
    if (!device?.enabled) return [];
    if ('position' in member) {
      const {negative, positive} = member.position;
      if (device.kind !== 'servo' || negative === null || positive === null) return [];
      return [{deviceId:device.id, command:'position', negative, positive, holdOnStop:device.stopPosition === null}];
    }
    if (device.kind === 'servo') return [];
    if (device.kind === 'motor' && device.mode === 'velocity') {
      if (member.command !== 'velocity' || device.maxRpm === null) return [];
      return [{deviceId:device.id, command:'velocity', factor:member.scale * device.maxRpm}];
    }
    if (member.command === 'velocity') return [];
    return [{deviceId:device.id, command:'power', factor:member.scale * device.maxPower}];
  });
}

export function expandDeviceAction(project: Project, action: DeviceStep): DeviceStep[] {
  const group = project.robot.actuatorGroups?.find(group => group.id === action.deviceId);
  if (!group) return [action];
  const input = action.value ?? 0;
  return groupOutputs(project, group).flatMap<DeviceStep>(member => {
    if (action.command === 'stop') {
      if (member.command === 'position' && member.holdOnStop) return [];
      return [{type:'device', deviceId:member.deviceId, command:'stop'}];
    }
    let value: number;
    if (member.command === 'position') {
      const {negative, positive} = member;
      const target = negative + (positive - negative) * ((input + 1) / 2);
      if (input === -1) value = negative;
      else if (input === 1) value = positive;
      else value = Math.min(Math.max(negative, positive), Math.max(Math.min(negative, positive), target));
    } else value = input * member.factor;
    return [{type:'device', deviceId:member.deviceId, command:member.command, value}];
  });
}

export function createDevice(project: Project, preset: DevicePreset): Device {
  const labels = {intake:'Intake', flywheel:'Flywheel', motor:'Motor', servo:'Servo', 'continuous-servo':'Continuous servo'};
  const base = {id:availableId(project, 'device'), label:labels[preset], hardwareName:'', enabled:false,
    mount:{...project.robot.geometry.poseOrigin, heading:0}, direction:1 as const};
  if (preset === 'servo') return {...base, kind:'servo', minPosition:0, maxPosition:1, stopPosition:null};
  if (preset === 'continuous-servo') return {...base, kind:'continuous-servo', maxPower:1};
  return {...base, kind:'motor', mode:preset === 'flywheel' ? 'velocity' : 'power', maxPower:1,
    zeroPowerBehavior:preset === 'flywheel' ? 'FLOAT' : 'BRAKE', countsPerRevolution:null, maxRpm:null, velocityPidf:null};
}

export function defaultDeviceCommand(device: ActionTarget): DeviceStep {
  if (device.kind === 'servo') return {type:'device', deviceId:device.id, command:'position', value:device.minPosition};
  return {type:'device', deviceId:device.id, command:device.kind === 'motor' && device.mode === 'velocity' ? 'velocity' : 'power', value:0};
}

export function deviceCommandUnit(device: Device): string {
  return device.kind === 'servo' ? 'position 0–1' : device.kind === 'motor' && device.mode === 'velocity' ? 'RPM' : 'power −1–1';
}

/** An open-loop mechanism can power the motor socket while a passive pod uses its encoder pins. */
export function sharedMotorPod(project: Project, device: Device) {
  const hub = device.hub?.trim();
  if (!device.enabled || device.kind !== 'motor' || device.mode !== 'power'
    || project.robot.localization.type === 'drive-encoders' || !device.hardwareName.trim()
    || !hub || device.port === undefined || !Number.isInteger(device.port)
    || device.port < 0 || device.port > 3) return undefined;
  return project.robot.localization.pods.find(pod => podHardwareName(pod) === device.hardwareName
    && pod.encoderSource?.hub.trim() === hub && pod.encoderSource.channel === device.port);
}

/** Device validity is independent of drivetrain tuning and preserves disabled drafts. */
export function validateDevices(project: Project): Issue[] {
  const issues: Issue[] = [];
  const add = (path:string, message:string, severity:Issue['severity']='error') => issues.push({path,message,severity});
  const devices = project.robot.devices ?? [];
  const ids = new Set<string>();
  const names = new Set([...WHEEL_ROLES.map(role => project.robot.drive.motors[role].name), project.robot.imu.name]);
  const activePods = project.robot.localization.type === 'drive-encoders' ? [] : project.robot.localization.pods;
  const portKey = (hub:string, kind:'motor'|'servo', port:number) => JSON.stringify([hub.trim(), kind, port]);
  const occupied = new Set<string>();
  for (const motor of Object.values(project.robot.drive.motors)) {
    if (motor.hub && motor.port !== undefined) occupied.add(portKey(motor.hub, 'motor', motor.port));
  }
  for (const [index, device] of devices.entries()) {
    const path = `robot.devices.${index}`;
    const severity = device.enabled ? 'error' : 'warning';
    const check = (field:string, valid:boolean, message:string) => { if (!valid) add(`${path}.${field}`, message, severity); };
    if (!/^[A-Za-z][A-Za-z0-9_-]{0,63}$/u.test(device.id) || ids.has(device.id)) add(`${path}.id`, 'Use a unique stable device identifier.');
    ids.add(device.id);
    check('label', device.label.trim().length > 0, 'Enter a device label.');
    const sharedPod = sharedMotorPod(project, device);
    const hub = device.hub?.trim();
    const portKind = device.kind === 'motor' ? 'motor' : 'servo';
    const lastPort = portKind === 'motor' ? 3 : 5;
    if (device.port !== undefined) {
      check('port', Number.isInteger(device.port) && device.port >= 0 && device.port <= lastPort, `Enter a REV ${portKind} port from 0 to ${lastPort}.`);
      if (hub && device.enabled) {
        const address = portKey(hub, portKind, device.port);
        const podConflict = portKind === 'motor' && activePods.some(pod => pod !== sharedPod
          && pod.encoderSource?.hub.trim() === hub && pod.encoderSource.channel === device.port);
        check('port', !occupied.has(address), 'This hub output is already reserved for another motor or servo.');
        check('port', !podConflict, device.kind === 'motor' && device.mode === 'velocity'
          ? 'Velocity control needs the motor’s shaft encoder. Use a separate encoder channel for the tracking wheel.'
          : 'A tracking wheel uses this encoder channel. To share it, use the same hardware-map name, hub and port for the pod and its open-loop motor.');
        occupied.add(address);
      }
    }
    // A disabled device deliberately has no binding and may share a draft name.
    if (device.enabled) {
      check('hardwareName', !!device.hardwareName && device.hardwareName === device.hardwareName.trim()
        && !/[\x00-\x1F\x7F]/u.test(device.hardwareName), 'Enter the exact Robot Controller hardware-map name.');
      const podConflict = activePods.some(pod => podHardwareName(pod) === device.hardwareName && pod !== sharedPod);
      check('hardwareName', !names.has(device.hardwareName), 'This hardware-map name is already reserved for another output or the IMU.');
      check('hardwareName', !podConflict, 'A tracking wheel uses this hardware-map name. To share it, select an open-loop motor and enter the matching hub and port on both bindings.');
      names.add(device.hardwareName);
    }
    if (device.kind === 'servo') {
      check('minPosition', device.minPosition >= 0 && device.minPosition <= 1, 'Enter a minimum servo position from 0 to 1.');
      check('maxPosition', device.maxPosition >= 0 && device.maxPosition <= 1 && device.maxPosition > device.minPosition, 'Enter a maximum position from 0 to 1, greater than the minimum.');
      check('stopPosition', device.stopPosition === null || (device.stopPosition >= device.minPosition && device.stopPosition <= device.maxPosition), 'Choose a stop position within the configured servo range, or leave it unset to hold the last position.');
    } else {
      if (device.kind === 'continuous-servo' || device.mode === 'power') check('maxPower', device.maxPower > 0 && device.maxPower <= 1, 'Enter a maximum power greater than 0 and at most 1.');
      if (device.kind === 'motor' && device.mode === 'velocity') {
        check('countsPerRevolution', device.countsPerRevolution !== null && device.countsPerRevolution > 0, 'Enter decoded encoder counts per mechanism revolution, including gearing.');
        check('maxRpm', device.maxRpm !== null && device.maxRpm > 0, 'Enter a positive maximum mechanism speed in RPM.');
        if (device.maxRpm !== null && device.countsPerRevolution !== null) check('maxRpm', Number.isFinite(device.maxRpm * device.countsPerRevolution / 60), 'Choose a speed and encoder scale that produce a finite ticks-per-second target.');
        if (device.velocityPidf) for (const [key,value] of Object.entries(device.velocityPidf)) check(`velocityPidf.${key}`, value >= 0, 'Enter a nonnegative velocity PIDF coefficient.');
      }
    }
  }
  for (const [index, group] of (project.robot.actuatorGroups ?? []).entries()) {
    const path = `robot.actuatorGroups.${index}`;
    if (!/^[A-Za-z][A-Za-z0-9_-]{0,63}$/u.test(group.id) || ids.has(group.id))
      add(`${path}.id`, 'Use a unique identifier across devices and actuator groups.');
    ids.add(group.id);
    if (!group.label.trim()) add(`${path}.label`, 'Enter a group label.');
    if (!group.members.length) add(`${path}.members`, 'Choose at least one enabled device.');
    const members = new Set<string>();
    for (const [memberIndex, member] of group.members.entries()) {
      const memberPath = `${path}.members.${memberIndex}`;
      const device = devices.find(item => item.id === member.deviceId);
      if (!device?.enabled) add(`${memberPath}.deviceId`, 'Choose an existing enabled device.');
      if (members.has(member.deviceId)) add(`${memberPath}.deviceId`, 'Each member can appear only once in a group.');
      if ('position' in member) {
        if (device && device.kind !== 'servo') add(`${memberPath}.deviceId`, 'Position endpoints require a positional servo. Remove and re-add this member to use its current mode.');
        if (device?.kind === 'servo') for (const key of ['negative', 'positive'] as const) {
          const value = member.position[key];
          if (value === null || value < device.minPosition || value > device.maxPosition)
            add(`${memberPath}.position.${key}`, `Enter a position within the servo's range ${device.minPosition}–${device.maxPosition}.`);
        }
      } else {
        if (Math.abs(member.scale) > 1) add(`${memberPath}.scale`, 'Enter a signed output scale from −1 to 1.');
        if (device && defaultDeviceCommand(device).command !== (member.command ?? 'power'))
          add(`${memberPath}.deviceId`, 'The device control mode has changed. Remove and re-add this member to configure its new mapping.');
      }
      members.add(member.deviceId);
    }
  }
  const targets = actionTargets(project);
  const actions:{step:DeviceStep;path:string}[]=[];
  const markerIds=new Set<string>();
  for(const [index,step] of project.routine.steps.entries()){
    if(step.type==='device')actions.push({step,path:`routine.steps.${index}`});
    if('x' in step)for(const [markerIndex,marker] of (step.markers ?? []).entries()){
      const path=`routine.steps.${index}.markers.${markerIndex}`;
      if(!/^[A-Za-z][A-Za-z0-9_-]{0,63}$/u.test(marker.id) || markerIds.has(marker.id))add(`${path}.id`,'Use a unique stable path-action identifier.');
      markerIds.add(marker.id);
      if(marker.progress<0 || marker.progress>1)add(`${path}.progress`,'Place the action between 0% and 100% of its move.');
      const {id:_,progress:__,...command}=marker;
      actions.push({step:{type:'device',...command},path});
    }
  }
  for (const {step,path} of actions) {
    const device = targets.find(device => device.id === step.deviceId);
    if (!device) { add(`${path}.deviceId`, `The device or group "${step.deviceId}" for this ${step.command} command was removed or is missing. Select a configured target or add its binding in Robot inspector.`); continue; }
    if (!device.enabled) add(`${path}.deviceId`, `Enable and configure ${device.label} before using it in the route.`);
    if (step.command === 'stop') {
      if (step.value !== undefined) add(`${path}.value`, 'A stop command does not take a value.');
      if (device.kind === 'servo' && device.stopPosition === null) add(`${path}.command`, 'Set a servo stop position first, or use a position command.');
      continue;
    }
    const expected = defaultDeviceCommand(device).command;
    if (step.command !== expected) add(`${path}.command`, `${device.label} (${device.id}) uses ${expected} commands. Change this ${step.command} action to match its control mode.`);
    if (step.value === undefined) { add(`${path}.value`, 'Enter the device command value.'); continue; }
    if (step.command === 'position' && device.kind === 'servo' && (step.value < device.minPosition || step.value > device.maxPosition)) add(`${path}.value`, 'Keep the target inside the configured servo position range.');
    if (step.command === 'power' && device.kind !== 'servo' && Math.abs(step.value) > device.maxPower) add(`${path}.value`, 'Keep the power within this device’s configured limit.');
    if (step.command === 'velocity' && device.kind === 'motor' && device.maxRpm !== null && Math.abs(step.value) > device.maxRpm) add(`${path}.value`, 'Keep the target RPM within this device’s configured speed limit.');
  }
  return issues;
}

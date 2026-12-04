import { z } from 'zod';
import { canonicalJson, type Device, type DeviceStep, type Point, type Project } from '../project/index.ts';
import { defaultDeviceCommand, groupOutputs, sharedMotorPod } from '../project/devices.ts';
import { moveSpeedLimit, moveTravelLength } from '../project/timing.ts';
import { pedroJoins } from '../geometry/curves.ts';

const runner = 'pedro-routine-v1';
const features = ['paths', 'speed limits', 'turns', 'waits', 'device actions', 'path markers', 'reversal stops'] as const;
const targetSchema = z.object({
  id: z.string(), label: z.string(), binding: z.record(z.string()),
  command: z.enum(['power', 'velocity', 'position']), min: z.number().finite(), max: z.number().finite(),
  stop: z.boolean(),
});
const profileSchema = z.object({
  name: z.string(), runner: z.string(), features: z.array(z.string()),
  maxWheelVel: z.number().finite().positive().nullable(), targets: z.array(targetSchema),
});
export type PedroSetupProfile = z.infer<typeof profileSchema>;
type Target = z.infer<typeof targetSchema>;

function deviceTarget(project: Project, device: Device): Target {
  // Ordinary wiring notes are informational. Shared channels also affect output ownership.
  const binding: Target['binding'] = {
    'device type': device.kind, 'hardware name': device.hardwareName,
    direction: device.direction === 1 ? 'forward' : 'reverse',
  };
  let min: number, max: number;
  if (device.kind === 'servo') {
    min = device.minPosition;
    max = device.maxPosition;
    binding['stop position'] = device.stopPosition === null ? 'hold' : String(device.stopPosition);
  } else {
    max = device.kind === 'motor' && device.mode === 'velocity' ? device.maxRpm ?? 0 : device.maxPower;
    min = -max;
    if (device.kind === 'motor') {
      binding['zero-power behavior'] = device.zeroPowerBehavior;
      const source = sharedMotorPod(project, device)?.encoderSource;
      if (source) binding['shared pod encoder'] = `${source.hub.trim()} channel ${source.channel}`;
      if (device.mode === 'velocity') {
        binding['encoder counts per revolution'] = String(device.countsPerRevolution);
        binding['velocity PIDF'] = device.velocityPidf ? canonicalJson(device.velocityPidf) : 'controller default';
      }
    }
  }
  return {
    id: device.id, label: device.label, binding,
    command: defaultDeviceCommand(device).command as Target['command'], min, max,
    stop: device.kind !== 'servo' || device.stopPosition !== null,
  };
}

export function createPedroSetupProfile(project: Project): PedroSetupProfile {
  const targets = (project.robot.devices ?? []).filter(device => device.enabled).map(device => deviceTarget(project, device));
  const byId = new Map(targets.map(target => [target.id, target]));
  for (const group of project.robot.actuatorGroups ?? []) {
    const outputs = groupOutputs(project, group);
    const binding: Target['binding'] = {};
    for (const [index, output] of outputs.entries()) {
      const prefix = `member ${index + 1}`;
      binding[`${prefix} ID`] = output.deviceId;
      binding[`${prefix} command`] = output.command;
      if (output.command === 'position') {
        binding[`${prefix} negative endpoint`] = String(output.negative);
        binding[`${prefix} positive endpoint`] = String(output.positive);
      } else binding[`${prefix} output factor`] = String(output.factor);
      for (const [name, value] of Object.entries(byId.get(output.deviceId)!.binding)) {
        binding[`${prefix} ${name}`] = value;
      }
    }
    targets.push({
      id: group.id, label: group.label, binding, command: 'power', min: -1, max: 1, stop: true,
    });
  }
  return {name: project.name, runner, features: [...features], maxWheelVel: project.limits.maxWheelVel, targets};
}

/** Accept the manifest from a full Pedro setup, including manifests emitted before single-file support. */
export function readPedroSetupManifest(text: string): PedroSetupProfile {
  const manifest = JSON.parse(text);
  if (manifest?.backend !== 'pedro-3.0') throw new Error('Choose manifest.json from a Pedro full robot setup.');
  if (!Object.hasOwn(manifest, 'pedroSetup')) {
    return {name: 'Earlier Pedro setup', runner: 'unversioned', features: [], maxWheelVel: null, targets: []};
  }
  return readPedroSetupProfile(manifest.pedroSetup);
}

export function readPedroSetupProfile(value: unknown): PedroSetupProfile {
  const result = profileSchema.safeParse(value);
  if (!result.success) throw new Error('The Pedro setup manifest has incomplete capability information. Export a fresh full robot setup.');
  return result.data;
}

/** Compare only features and device bindings this route will actually invoke. */
export function pedroRouteCompatibility(project: Project, profile?: PedroSetupProfile): string[] {
  if (!profile) return [];
  if (profile.runner !== runner) return [
    'This setup does not declare single-file runner support. Install the full robot setup containing PedroRoutine.java, the PlannedPedroAuto(PedroRoutine) constructor, and PlannedPedroRoute.withSpeed.',
  ];
  const problems = new Set<string>();
  const supported = new Set(profile.features);
  const available = new Map(profile.targets.map(target => [target.id, target]));
  const expected = new Map(createPedroSetupProfile(project).targets.map(target => [target.id, target]));
  function feature(name: typeof features[number], where: string) {
    if (!supported.has(name)) problems.add(`${where} requires ${name}. Update the shared runner using Export full robot setup.`);
  }
  function action(step: Pick<DeviceStep,'deviceId'|'command'|'value'>, where: string) {
    feature('device actions', where);
    const current = available.get(step.deviceId), wanted = expected.get(step.deviceId);
    const ref = `${where} calls ${step.command} on ${wanted?.label ?? step.deviceId} (${step.deviceId})`;
    if (!current) problems.add(`${ref}. Add this target to PlannedDevices using Export full robot setup.`);
    else if (step.command === 'stop' ? !current.stop : step.command !== current.command) {
      problems.add(`${ref}. The selected setup supports ${current.command}${current.stop ? ' and stop' : ''}. Update the action or its PlannedDevices binding.`);
    } else if (step.value !== undefined && (step.value < current.min || step.value > current.max)) {
      problems.add(`${ref} with value ${step.value}. The installed range is ${current.min} to ${current.max}. Adjust the action or update the device limit in the full setup.`);
    } else if (wanted) {
      const fields = new Set([...Object.keys(wanted.binding), ...Object.keys(current.binding)]);
      const differences = [...fields].filter(key => current.binding[key] !== wanted.binding[key])
        .map(key => `${key} is ${current.binding[key] ?? 'unset'} in the setup and ${wanted.binding[key] ?? 'unset'} in the project`);
      if (differences.length) problems.add(`${ref}. Its ${differences.join(', ')}. Update the binding in PlannedDevices using the full setup.`);
    }
  }
  const joins = pedroJoins(project.routine);
  let position: Point = project.routine.start;
  project.routine.steps.forEach((step, index) => {
    const where = `Step ${index + 1}`;
    if ('x' in step) {
      feature('paths', where);
      feature('speed limits', where);
      if (joins.get(index)?.reversal) feature('reversal stops', where);
      const length = step.timing?.mode === 'duration' ? moveTravelLength(position, step, project.exportTarget) : 0;
      const speed = moveSpeedLimit(step.timing, length, project.limits.maxWheelVel);
      if (profile.maxWheelVel !== null && speed > profile.maxWheelVel) {
        problems.add(`${where} requests ${Number(speed.toFixed(4))} in/s. The selected setup caps speed at ${profile.maxWheelVel} in/s. Lower the move limit or update MAX_WHEEL_VEL in the full setup.`);
      }
      position = step;
      for (const marker of step.markers ?? []) {
        const at = `${where} marker “${marker.id}”`;
        feature('path markers', at);
        action(marker, at);
      }
    } else if (step.type === 'device') action(step, where);
    else feature(step.type === 'turn' ? 'turns' : 'waits', where);
  });
  return [...problems];
}

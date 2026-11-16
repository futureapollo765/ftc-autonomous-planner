import { readFile } from 'node:fs/promises';
import type { Project } from '../project/index.ts';
import { exportRoadRunnerBundleWithAssets } from './core.ts';

export { generateRoute } from './core.ts';

export async function exportBundle(project: Project): Promise<Record<string, string>> {
  const [pins, drive, trackingMath] = await Promise.all([
    readFile(new URL('../../fixtures/ftc/pin.json', import.meta.url), 'utf8'),
    readFile(new URL('./templates/PlannerMecanumDrive.java', import.meta.url), 'utf8'),
    readFile(new URL('./templates/TrackingWheelMath.java', import.meta.url), 'utf8'),
  ]);
  return exportRoadRunnerBundleWithAssets(project, { pins: JSON.parse(pins), drive, trackingMath });
}

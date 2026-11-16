import { readFile } from 'node:fs/promises';
import type { Project } from '../project/index.ts';
import { exportPedroBundleWithAssets } from './core.ts';

export { generatePedroRoute } from './core.ts';

export async function exportPedroBundle(project: Project): Promise<Record<string, string>> {
  const [pins, PlannedPedroAuto, PlannerPedroRobot, PlannerPedroLocalizer, trackingMath] = await Promise.all([
    readFile(new URL('../../fixtures/pedro/pin.json', import.meta.url), 'utf8'),
    readFile(new URL('./templates/PlannedPedroAuto.java', import.meta.url), 'utf8'),
    readFile(new URL('./templates/PlannerPedroRobot.java', import.meta.url), 'utf8'),
    readFile(new URL('./templates/PlannerPedroLocalizer.java', import.meta.url), 'utf8'),
    readFile(new URL('../export-roadrunner/templates/TrackingWheelMath.java', import.meta.url), 'utf8'),
  ]);
  return exportPedroBundleWithAssets(project, {
    pins: JSON.parse(pins), templates: { PlannedPedroAuto, PlannerPedroRobot, PlannerPedroLocalizer }, trackingMath,
  });
}

export { exportPedroBundle as exportBundle };

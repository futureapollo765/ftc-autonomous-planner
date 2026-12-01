import { readFile } from 'node:fs/promises';
import type { Project } from '../project/index.ts';
import { exportPedroBundleWithAssets, pedroTemplateNames, type PedroExportAssets } from './core.ts';

export { generatePedroRoute, exportPedroProgram } from './core.ts';

export async function exportPedroBundle(project: Project): Promise<Record<string, string>> {
  const [pins, templateEntries, trackingMath] = await Promise.all([
    readFile(new URL('../../fixtures/pedro/pin.json', import.meta.url), 'utf8'),
    Promise.all(pedroTemplateNames.map(async name => [
      name, await readFile(new URL(`./templates/${name}.java`, import.meta.url), 'utf8'),
    ] as const)),
    readFile(new URL('../export-roadrunner/templates/TrackingWheelMath.java', import.meta.url), 'utf8'),
  ]);
  const templates = Object.fromEntries(templateEntries) as PedroExportAssets['templates'];
  return exportPedroBundleWithAssets(project, { pins: JSON.parse(pins), templates, trackingMath });
}

export { exportPedroBundle as exportBundle };

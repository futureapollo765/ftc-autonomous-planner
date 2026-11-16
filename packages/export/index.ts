import type { Project } from '../project/index.ts';
import { exportBundle as exportRoadRunner } from '../export-roadrunner/index.ts';
import { exportBundle as exportPedro } from '../export-pedro/index.ts';
export function exportBundle(project: Project): Promise<Record<string,string>> {
  return project.exportTarget === 'pedro-3.0' ? exportPedro(project) : exportRoadRunner(project);
}

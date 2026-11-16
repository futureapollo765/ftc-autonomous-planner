import type { Project } from '../project/index.ts';
import { resolveProject } from './index.ts';
import { resolvePedroProject } from './pedro.ts';

export function resolveForBackend(project: Project) {
  return project.exportTarget === 'pedro-3.0' ? resolvePedroProject(project) : resolveProject(project);
}

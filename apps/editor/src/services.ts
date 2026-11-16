import { parseProject, serializeProject, type Project } from '../../../packages/project/index.ts';
import type { CompilationResult } from '../../../packages/planning/index.ts';

export const browserOnly = import.meta.env.MODE === 'pages';

export async function loadServerProject(): Promise<Project> {
  const response = await fetch('/api/project');
  if (!response.ok) throw new Error('The local project could not be opened.');
  return parseProject(JSON.stringify(await response.json()));
}

async function request(path: string, project: Project, signal?: AbortSignal) {
  const response = await fetch(path, {
    method: 'POST', headers: { 'Content-Type': 'application/json' },
    body: serializeProject(project), signal,
  });
  const value = await response.json();
  if (!response.ok) throw new Error(value.error);
  return value;
}

export function previewProject(project: Project, signal: AbortSignal): Promise<CompilationResult> {
  if (!browserOnly) return request('/api/preview', project, signal);
  return new Promise((resolve, reject) => {
    if (signal.aborted) { reject(new DOMException('Preview cancelled', 'AbortError')); return; }
    const worker = new Worker(new URL('./preview.worker.ts', import.meta.url), { type: 'module' });
    const stop = () => { worker.terminate(); signal.removeEventListener('abort', abort); };
    const abort = () => { stop(); reject(new DOMException('Preview cancelled', 'AbortError')); };
    signal.addEventListener('abort', abort, { once: true });
    worker.onmessage = event => {
      stop();
      if (event.data.error) reject(new Error(event.data.error));
      else resolve(event.data.result);
    };
    worker.onerror = () => { stop(); reject(new Error('Browser preview could not start. Project editing and saving are still available.')); };
    worker.postMessage(project);
  });
}

export async function exportProject(project: Project): Promise<Record<string, string>> {
  if (!browserOnly) return request('/api/export', project);
  const { exportBundle } = await import('../../../packages/export/browser.ts');
  return exportBundle(project);
}

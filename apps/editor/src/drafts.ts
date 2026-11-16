import { parseProject, serializeProject, type Project } from '../../../packages/project/index.ts';

export const MAX_PROJECT_BYTES = 20_000_000;
const MAX_DRAFT_BYTES = 2_000_000;
type DraftStorage = Pick<Storage, 'getItem' | 'setItem'>;
export type DraftState = { project?: Project; raw: string | null; problem?: string };

export function readDraft(storage: DraftStorage, key: string): DraftState {
  let raw: string | null = null;
  try {
    raw = storage.getItem(key);
    if (raw === null) return { raw };
    if (new TextEncoder().encode(raw).length > MAX_DRAFT_BYTES) throw new Error('Draft too large');
    return { raw, project: parseProject(raw) };
  } catch {
    return { raw, problem: raw === null
      ? 'Browser storage is unavailable. Use Save project to keep a file.'
      : 'The saved draft could not be opened. Download it before replacing it.' };
  }
}

/** Refuse to overwrite another tab's draft or an unreadable saved project. */
export function saveDraft(storage: DraftStorage, key: string, project: Project, expected: string | null): string {
  if (storage.getItem(key) !== expected) throw new Error('Another tab changed the saved draft. Save a project file before replacing it.');
  const raw = serializeProject(project);
  if (new TextEncoder().encode(raw).length > MAX_DRAFT_BYTES) throw new Error('This project is too large for a browser draft. Use Save project.');
  storage.setItem(key, raw);
  return raw;
}

export function projectFile(project: Project): string {
  const raw = serializeProject(project);
  if (new TextEncoder().encode(raw).length > MAX_PROJECT_BYTES) throw new Error('Project files support up to 20 MB. Split this project into smaller routines before saving.');
  return raw;
}

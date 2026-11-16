import assert from 'node:assert/strict';
import test from 'node:test';
import { projectFile, readDraft, saveDraft } from '../apps/editor/src/drafts.ts';
import { pedroExampleProject, serializeProject } from '../packages/project/index.ts';

function storage(initial: string | null = null) {
  let value = initial;
  return { getItem: () => value, setItem: (_key: string, next: string) => { value = next; } };
}

test('browser drafts retain projects and refuse to overwrite a different tab', () => {
  const store = storage(), project = pedroExampleProject();
  assert.deepEqual(readDraft(store, 'draft'), { raw: null });
  const first = saveDraft(store, 'draft', project, null);
  assert.deepEqual(readDraft(store, 'draft').project, project);
  project.name = 'Another tab';
  const second = saveDraft(store, 'draft', project, first);
  assert.throws(() => saveDraft(store, 'draft', pedroExampleProject(), first), /Another tab/);
  assert.equal(store.getItem(), second);
});

test('corrupt, oversized and unavailable browser drafts fail without erasing stored data', () => {
  for (const raw of ['not JSON', 'x'.repeat(2_000_001)]) {
    const store = storage(raw);
    assert.match(readDraft(store, 'draft').problem!, /could not be opened/);
    assert.equal(store.getItem(), raw);
  }
  const disabled = { getItem: () => { throw new Error('denied'); }, setItem: () => { throw new Error('denied'); } };
  assert.match(readDraft(disabled, 'draft').problem!, /unavailable/);
  assert.throws(() => saveDraft(disabled, 'draft', pedroExampleProject(), null), /denied/);
  const store = storage(serializeProject(pedroExampleProject()));
  const before = store.getItem();
  const huge = pedroExampleProject(); huge.name = 'x'.repeat(2_000_001);
  assert.throws(() => saveDraft(store, 'draft', huge, before), /too large/);
  assert.equal(store.getItem(), before);
  assert.equal(JSON.parse(projectFile(huge)).name, huge.name, 'a project larger than the draft allowance can still be saved and reopened');
  huge.name = 'x'.repeat(20_000_001);
  assert.throws(() => projectFile(huge), /20 MB/);
});

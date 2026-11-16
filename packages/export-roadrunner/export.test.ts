import assert from 'node:assert/strict';
import { test } from 'node:test';
import { resolveProject } from '../planning/index.ts';
import { exampleProject, parseProject, serializeProject, type Project } from '../project/index.ts';
import { exportBundle, generateRoute } from './index.ts';

test('reordering JSON object keys preserves the generated bundle', async () => {
  const project = exampleProject();
  const reordered = JSON.parse(JSON.stringify(project, (_key, value) => {
    if (value === null || typeof value !== 'object' || Array.isArray(value)) return value;
    return Object.fromEntries(Object.entries(value).reverse());
  })) as Project;

  assert.deepEqual(await exportBundle(reordered), await exportBundle(project));
});

test('saving and loading a westbound line with signed zero retains generated content', async () => {
  const project = exampleProject();
  project.routine = {
    start: { x: 10, y: 0, heading: 0 },
    steps: [{ type: 'line', x: 0, y: -0 }],
  };

  const reloaded = parseProject(serializeProject(project));
  assert.deepEqual(await exportBundle(reloaded), await exportBundle(project));
});

test('route generation emits legal Java double literals across magnitude ranges', () => {
  const { motion } = resolveProject(exampleProject());
  motion.start = { x: 1e21, y: -1e-7, heading: 0 };

  assert.match(generateRoute(motion), /new Pose2d\(1e\+21, -1e-7, 0\.0\)/u);
});

import assert from 'node:assert/strict';
import { mkdtemp, readFile, rm } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import test from 'node:test';
import { fileURLToPath, pathToFileURL } from 'node:url';
import { build } from 'vite';
import { createDevice } from '../project/devices.ts';
import { exampleProject, pedroExampleProject, type Project } from '../project/index.ts';
import { exportBundle } from './index.ts';

function configured(project: Project): Project {
  const result = structuredClone(project);
  result.robot.devices = [];
  for (const preset of ['intake', 'flywheel', 'servo', 'continuous-servo'] as const) {
    const device = createDevice(result, preset);
    device.enabled = true; device.hardwareName = preset;
    if (device.kind === 'motor' && device.mode === 'velocity') {
      device.countsPerRevolution = 28; device.maxRpm = 6000;
    }
    result.robot.devices.push(device);
  }
  const first = result.routine.steps.find(step => 'x' in step)!;
  if ('x' in first) first.markers = [
    { id: 'intake-start', progress: 0, deviceId: 'device-1', command: 'power', value: .7 },
    { id: 'flywheel-start', progress: .3, deviceId: 'device-2', command: 'velocity', value: 3200 },
    { id: 'servo-move', progress: .3, deviceId: 'device-3', command: 'position', value: .65 },
    { id: 'intake-stop', progress: 1, deviceId: 'device-1', command: 'stop' },
  ];
  result.routine.steps.push({ type: 'device', deviceId: 'device-4', command: 'power', value: -.5 });
  return result;
}

test('built browser exporters embed all assets and produce byte-identical CLI bundles', { timeout: 60_000 }, async () => {
  const temporary = await mkdtemp(join(tmpdir(), 'ftc-browser-export-'));
  try {
    await build({
      configFile: false, logLevel: 'silent',
      build: {
        outDir: temporary, emptyOutDir: true, minify: false,
        lib: { entry: fileURLToPath(new URL('./browser.ts', import.meta.url)), formats: ['es'], fileName: () => 'browser.mjs' },
      },
    });
    const artifact = join(temporary, 'browser.mjs');
    const source = await readFile(artifact, 'utf8');
    assert.doesNotMatch(source, /node:fs|node:child_process|__vite-browser-external|fetch\(/u);
    const browser = await import(pathToFileURL(artifact).href) as { exportBundle: typeof exportBundle };
    const license = await readFile(new URL('../../LICENSE', import.meta.url), 'utf8');
    assert.match(license, /Anthropic and Claude exclusion/);
    assert.doesNotMatch(license, /\*\//);
    const projects = [exampleProject(), pedroExampleProject()];
    for (const project of [...projects, ...projects.map(configured)]) {
      const bundle = await browser.exportBundle(project);
      assert.deepEqual(bundle, await exportBundle(project));
      assert.equal(bundle.LICENSE, license);
      assert.match(bundle['INTEGRATION.md'], /\(LICENSE\)/);
      for (const [name, text] of Object.entries(bundle)) {
        if (name.endsWith('.java')) {
          assert.equal(text.split(license).length, 2, name);
          assert.ok(text.endsWith(`/*\n${license}*/\n`), name);
        } else if (name.endsWith('.json')) {
          assert.equal(text.includes(license), false, name);
        }
      }
    }
    const invalid = configured(pedroExampleProject());
    invalid.robot.devices![0].enabled = false;
    await assert.rejects(browser.exportBundle(invalid), /Enable and configure Intake/);
  } finally {
    await rm(temporary, { recursive: true, force: true });
  }
});

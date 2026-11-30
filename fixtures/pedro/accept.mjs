import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { tsImport } from 'tsx/esm/api';
import { existsSync, mkdirSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';
import { chromium, expect } from '@playwright/test';
import { unzipSync } from 'fflate';
import { preview } from 'vite';
import { checkBundle, filesUnder } from './check.mjs';

const root = fileURLToPath(new URL('../../', import.meta.url));
const { createSdkFixture } = await tsImport('./project.ts', import.meta.url);
const { serializeProject } = await tsImport('../../packages/project/index.ts', import.meta.url);
const project = createSdkFixture();

async function browserExport(fixture) {
  const server = await preview({
    configFile: join(root, 'apps/editor/vite.config.ts'), mode: 'pages',
    preview: { host: '127.0.0.1', port: 0, strictPort: false },
  });
  const macChrome = '/Applications/Google Chrome.app/Contents/MacOS/Google Chrome';
  try {
    const browser = await chromium.launch({
      executablePath: process.env.FTC_PLAN_CHROME ?? (existsSync(macChrome) ? macChrome : undefined),
    });
    try {
      const page = await browser.newPage();
      const errors = [];
      page.on('pageerror', error => errors.push(error.message));
      await page.goto(server.resolvedUrls.local[0]);
      const input = page.getByLabel('Load project file');
      const name = page.getByLabel('Project name', { exact: true });
      await input.setInputFiles(fixture);
      await expect(name).toHaveValue(project.name);
      await name.fill(`${project.name} (field test)`);
      const download = async button => {
        const pending = page.waitForEvent('download');
        await page.getByRole('button', { name: button, exact: true }).click();
        return readFileSync(await (await pending).path());
      };
      const saved = await download('Save project');
      const savedProject = JSON.parse(saved);
      assert.deepEqual(savedProject, { ...project, name: `${project.name} (field test)` });
      await name.fill('Temporary');
      await input.setInputFiles({ name: 'reopened.ftcplan.json', mimeType: 'application/json', buffer: saved });
      await expect(name).toHaveValue(savedProject.name);
      await name.fill(project.name);
      const exported = unzipSync(await download('Export Java ↗'));
      assert.deepEqual(errors, []);
      return exported;
    } finally {
      await browser.close();
    }
  } finally {
    await server.close();
  }
}

const scratch = mkdtempSync(join(tmpdir(), 'ftc-plan-synthetic-'));
try {
  const fixture = join(scratch, 'synthetic.ftcplan.json');
  writeFileSync(fixture, serializeProject(project));
  const cli = join(scratch, 'cli'), browser = join(scratch, 'browser');
  execFileSync('npm', ['run', 'build:pages'], { cwd: root, stdio: 'inherit' });
  execFileSync('npm', ['run', 'planner', '--', 'export', fixture, cli], { cwd: root, stdio: 'inherit' });
  const archive = await browserExport(fixture);
  const files = filesUnder(cli);
  assert.deepEqual(Object.keys(archive).sort(), files);
  for (const name of files) {
    assert.deepEqual(Buffer.from(archive[name]), readFileSync(join(cli, name)), `Exports differ: ${name}`);
    mkdirSync(dirname(join(browser, name)), { recursive: true });
    writeFileSync(join(browser, name), archive[name]);
  }
  for (const bundle of [cli, browser]) {
    console.log(`Checking ${bundle === cli ? 'CLI' : 'browser'} export (${files.length} files, browser and CLI contents match).`);
    checkBundle(bundle, true);
  }
} finally {
  rmSync(scratch, { recursive: true, force: true });
}

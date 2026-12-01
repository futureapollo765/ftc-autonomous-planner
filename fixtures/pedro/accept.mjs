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
const { createSdkFixture, createProgramFixtures } = await tsImport('./project.ts', import.meta.url);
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
      const name = page.getByLabel('Program title', { exact: true });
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
      const setup = unzipSync(await download('Export full robot setup'));
      const programs = new Map();
      const expectedNames = ['BlueHive.java', 'Auto4PointCycle.java'];
      for (const [index, sample] of createProgramFixtures().entries()) {
        await input.setInputFiles({name: 'sample.ftcplan.json', mimeType: 'application/json', buffer: Buffer.from(serializeProject(sample))});
        await expect(name).toHaveValue(sample.name);
        const pending = page.waitForEvent('download');
        await page.getByRole('button', {name: 'Export Pedro route (.java)', exact: true}).click();
        const program = await pending;
        assert.equal(program.suggestedFilename(), expectedNames[index]);
        programs.set(program.suggestedFilename(), readFileSync(await program.path()));
      }
      assert.deepEqual(errors, []);
      return {setup, programs};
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
  execFileSync('npm', ['run', 'planner', '--', 'export-setup', fixture, cli], { cwd: root, stdio: 'inherit' });
  const {setup: archive, programs} = await browserExport(fixture);
  const files = filesUnder(cli);
  assert.deepEqual(Object.keys(archive).sort(), files);
  for (const name of files) {
    assert.deepEqual(Buffer.from(archive[name]), readFileSync(join(cli, name)), `Exports differ: ${name}`);
    mkdirSync(dirname(join(browser, name)), { recursive: true });
    writeFileSync(join(browser, name), archive[name]);
  }
  console.log(`Checking CLI setup (${files.length} files identical to the browser ZIP).`);
  checkBundle(cli, true);
  for (const [name, source] of programs) {
    writeFileSync(join(browser, 'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/ftcplan', name), source);
  }
  console.log('Checking the downloaded browser setup and two separately downloaded Java programs together.');
  checkBundle(browser, true, fileURLToPath(new URL('./program-tests/DownloadedProgramsTest.java', import.meta.url)));
} finally {
  rmSync(scratch, { recursive: true, force: true });
}

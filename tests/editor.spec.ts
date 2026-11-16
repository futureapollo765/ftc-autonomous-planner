import { readFile } from 'node:fs/promises';
import { expect, test, type Locator } from '@playwright/test';
import { strFromU8, unzipSync } from 'fflate';
import { configurationHash, parseProject, projectHash } from '../packages/project/index.ts';

async function canvasPoint(canvas: Locator, x: number, y: number) {
  const bounds = await canvas.boundingBox();
  if (!bounds) throw new Error('The field canvas is not visible');
  const { width, height } = bounds;
  const scale = Math.min(width, height) * 680 / (144 * 800);
  return {
    x: bounds.x + width / 2 + x * scale,
    y: bounds.y + height / 2 - y * scale,
  };
}

test('robot inspector updates wheel signs, checks hardware, and tracks calibration', async ({ page }, info) => {
  await page.goto('/');
  await expect(page.getByText('Road Runner trajectory preview', { exact: true })).toBeVisible();
  const exportButton = page.getByRole('button', { name: /Export Java/ });
  await expect(exportButton).toBeEnabled();
  await page.getByRole('button', { name: 'Robot inspector' }).click();
  await expect(page.getByLabel(/Top-down chassis/)).toBeVisible();
  const wheelRow = page.getByRole('row', { name: /Wheel travel/ });
  const strafe = page.getByRole('button', { name: 'Strafe left' });
  await strafe.click();
  await expect(strafe).toHaveAttribute('aria-pressed', 'true');
  await expect(wheelRow.getByRole('cell')).toHaveText(['−', '+', '+', '−']);
  await page.getByRole('button', { name: 'Turn counterclockwise' }).click();
  await expect(wheelRow.getByRole('cell')).toHaveText(['−', '+', '−', '+']);
  await page.getByRole('button', { name: 'Front right' }).click();
  await expect(page.getByLabel('Motor hardware-map name')).toHaveValue('frontRight');
  await page.getByLabel('Motor hardware-map name').fill('rightDriveFront');
  await page.getByLabel(/Motor direction/).selectOption('-1');
  await expect(page.getByLabel(/Encoder direction/)).toHaveValue('1');
  await expect(page.getByRole('row', { name: /Motor output/ }).getByRole('cell').nth(1)).toHaveText('−');
  await expect(page.getByRole('row', { name: /Localizer encoder/ }).getByRole('cell').nth(1)).toHaveText('+');
  await page.getByLabel('Body length (in)').fill('18');
  await expect(page.getByText('Calibration stale', { exact: true })).toBeVisible();
  await expect(exportButton).toBeDisabled();
  await expect(page.getByText(/Review calibration after the geometry or hardware change/)).toBeVisible();

  await page.getByText('Hardware bindings', { exact: true }).click();
  await page.getByLabel('USB ports face').selectOption('DOWN');
  await expect(page.locator('.validation').getByText(/Choose a direction perpendicular to the logo-facing direction/)).toBeVisible();
  await expect(page.getByText('Geometric preview', { exact: true })).toBeVisible();
  await page.getByLabel('USB ports face').selectOption('FORWARD');
  await page.getByText(/^Motion and calibration/).click();
  await page.getByRole('button', { name: 'Record as assumed' }).click();
  await expect(page.getByText('Calibration assumed', { exact: true })).toBeVisible();
  await expect(exportButton).toBeEnabled();
  await expect(page.getByText('Road Runner trajectory preview', { exact: true })).toBeVisible();

  await page.locator('aside.inspector').evaluate(panel => { panel.scrollTop = 0; });
  await page.evaluate(() => window.scrollTo(0, 0));
  await page.screenshot({ path: info.outputPath('robot-inspector.png'), fullPage: true });
});

test('edits and plays a route, restores saved data and downloads the Java bundle', async ({ page }, info) => {
  await page.goto('/');
  const ready = page.getByText('Road Runner trajectory preview', { exact: true });
  await expect(ready).toBeVisible();

  const startX = page.getByLabel('Start X (in)');
  const startY = page.getByLabel('Start Y (in)');
  await expect(startX).toHaveValue('-48');
  await expect(startY).toHaveValue('-24');

  const canvas = page.getByRole('img', { name: 'Autonomous field editor' });
  await canvas.scrollIntoViewIfNeeded();
  const from = await canvasPoint(canvas, -48, -24);
  const to = await canvasPoint(canvas, -42, -18);
  await page.mouse.move(from.x, from.y);
  await page.mouse.down();
  await page.mouse.move(to.x, to.y, { steps: 8 });
  await page.mouse.up();
  await expect.poll(async () => Number(await startX.inputValue())).toBeCloseTo(-42, 0);
  await expect.poll(async () => Number(await startY.inputValue())).toBeCloseTo(-18, 0);
  await page.getByRole('button', { name: 'Undo', exact: true }).click();
  await expect(startX).toHaveValue('-48');
  await expect(startY).toHaveValue('-24');
  await page.getByRole('button', { name: 'Redo', exact: true }).click();
  await expect.poll(async () => Number(await startX.inputValue())).toBeCloseTo(-42, 0);

  await page.getByRole('button', { name: 'Place line on field' }).click();
  await canvas.scrollIntoViewIfNeeded();
  const endpoint = await canvasPoint(canvas, 12, 30);
  await page.mouse.click(endpoint.x, endpoint.y);
  const targetX = page.getByLabel('Target X (in)');
  await expect.poll(async () => Number(await targetX.inputValue())).toBeCloseTo(12, 0);
  await targetX.fill('16');
  await page.getByRole('button', { name: '+ Turn', exact: true }).click();
  await page.getByLabel('Turn angle (deg)').fill('390');
  await page.getByRole('button', { name: '+ Wait', exact: true }).click();
  await page.getByLabel('Wait duration (s)').fill('1.5');
  await expect(ready).toBeVisible();

  const range = page.getByRole('slider', { name: 'Playback timeline' });
  await page.getByRole('button', { name: 'Play', exact: true }).click();
  await expect.poll(async () => Number(await range.inputValue())).toBeGreaterThan(0.1);
  await page.getByRole('button', { name: 'Pause', exact: true }).click();
  await expect(page.getByRole('button', { name: 'Play', exact: true })).toBeVisible();
  await range.press('End');
  await expect.poll(async () => Number(await range.inputValue())).toBeCloseTo(Number(await range.getAttribute('max')), 1);
  await expect(page.getByText(/X 16\.0 .*480\.0 deg/)).toBeVisible();

  const projectName = page.getByRole('textbox', { name: 'Project name' });
  await projectName.fill('Browser field smoke');
  const savedProject = page.waitForEvent('download');
  await page.getByRole('button', { name: 'Save project' }).click();
  const saved = await savedProject;
  expect(saved.suggestedFilename()).toBe('project.ftcplan.json');
  const savedPath = await saved.path();
  const project = parseProject(await readFile(savedPath, 'utf8'));
  expect(project.name).toBe('Browser field smoke');
  expect(project.routine.steps.slice(-3).map(step => step.type)).toEqual(['line', 'turn', 'wait']);

  await projectName.fill('Transient edit');
  const picker = page.waitForEvent('filechooser');
  await page.getByRole('button', { name: 'Open project' }).click();
  await (await picker).setFiles({ name: 'project.ftcplan.json', mimeType: 'application/json', buffer: await readFile(savedPath) });
  await expect(projectName).toHaveValue('Browser field smoke');
  await expect(ready).toBeVisible();

  const javaDownload = page.waitForEvent('download');
  await page.getByRole('button', { name: /Export Java/ }).click();
  const bundle = await javaDownload;
  expect(bundle.suggestedFilename()).toBe('ftc-autonomous.zip');
  const files = unzipSync(await readFile(await bundle.path()));
  const prefix = 'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/ftcplan/';
  expect(Object.keys(files).sort()).toEqual([
    'INTEGRATION.md', 'manifest.json', 'project.ftcplan.json', 'resolved-motion.json',
    ...['PlannedAuto.java', 'PlannedRobotConfig.java', 'PlannedRoute.java', 'PlannerMecanumDrive.java']
      .map(filename => prefix + filename),
  ].sort());
  expect(parseProject(strFromU8(files['project.ftcplan.json']))).toEqual(project);
  const manifest = JSON.parse(strFromU8(files['manifest.json']));
  expect(manifest.projectHash).toBe(projectHash(project));
  expect(manifest.configurationHash).toBe(configurationHash(project));
  expect(manifest.dependencies.ftcSdk).toBe('11.0.0');
  expect(strFromU8(files[prefix + 'PlannedRoute.java'])).toContain('.waitSeconds(1.5)');

  await page.locator('aside.inspector').evaluate(panel => { panel.scrollTop = 0; });
  await page.evaluate(() => window.scrollTo(0, 0));
  await page.screenshot({ path: info.outputPath('route-editor.png'), fullPage: true });
});

test('keeps the newest preview when an older Road Runner response arrives late', async ({ page }) => {
  // Simulate an obsolete response still being delivered after the editor aborts its fetch.
  // Both responses are compiled by the actual worker.
  await page.addInitScript(() => {
    const originalFetch = window.fetch.bind(window);
    window.fetch = async (input, options) => {
      if (input !== '/api/preview' || typeof options?.body !== 'string') return originalFetch(input, options);
      const project = JSON.parse(options.body);
      const response = await originalFetch(input, { ...options, signal: undefined });
      if (project.routine.start.x === -48) {
        const parse = response.json.bind(response);
        response.json = async () => {
          const payload = await parse();
          requestAnimationFrame(() => requestAnimationFrame(() => {
            document.documentElement.dataset.oldPreviewProcessed = 'true';
          }));
          return payload;
        };
      }
      return response;
    };
  });

  let markHeld!: () => void;
  let release!: () => void;
  const held = new Promise<void>(resolve => { markHeld = resolve; });
  const released = new Promise<void>(resolve => { release = resolve; });
  let delayInitial = true;
  await page.route('**/api/preview', async route => {
    if (delayInitial && route.request().postDataJSON().routine.start.x === -48) {
      delayInitial = false;
      const response = await route.fetch();
      markHeld();
      await released;
      await route.fulfill({ response });
    } else {
      await route.continue();
    }
  });

  const previewStatus = page.locator('.trajectory-status strong');
  await page.goto('/');
  try {
    await held;
    await expect(previewStatus).toHaveText('Geometric preview');
    await page.getByLabel('Start X (in)').fill('-36');
    await expect(previewStatus).toHaveText('Road Runner trajectory preview');
    await expect(page.getByText(/X -36\.0 · Y -24\.0/)).toBeVisible();
  } finally {
    release();
  }
  await expect(page.locator('html')).toHaveAttribute('data-old-preview-processed', 'true');
  await expect(previewStatus).toHaveText('Road Runner trajectory preview');
  await expect(page.getByRole('button', { name: 'Play', exact: true })).toBeEnabled();
  await expect(page.getByText(/X -36\.0 · Y -24\.0/)).toBeVisible();
});

test('field point placement works at a compact viewport width', async ({ page }) => {
  await page.setViewportSize({ width: 680, height: 850 });
  await page.goto('/');
  const canvas = page.getByRole('img', { name: 'Autonomous field editor' });
  await page.getByRole('button', { name: 'Place line on field' }).click();
  await canvas.scrollIntoViewIfNeeded();
  const point = await canvasPoint(canvas, 18, -6);
  await page.mouse.click(point.x, point.y);
  const targetX = page.getByLabel('Target X (in)');
  const targetY = page.getByLabel('Target Y (in)');
  await expect.poll(async () => Number(await targetX.inputValue())).toBeCloseTo(18, 0);
  await expect.poll(async () => Number(await targetY.inputValue())).toBeCloseTo(-6, 0);
  await expect(page.getByText('Road Runner trajectory preview', { exact: true })).toBeVisible();
  expect(await page.evaluate(() => document.documentElement.scrollWidth)).toBe(680);
});

test('editor startup and trajectory preview contact only the local app', async ({ page, baseURL }) => {
  const externalRequests: string[] = [];
  page.on('request', request => {
    const url = new URL(request.url());
    if (url.origin !== new URL(baseURL!).origin) externalRequests.push(url.origin);
  });
  await page.goto('/');
  await expect(page.getByText('Road Runner trajectory preview', { exact: true })).toBeVisible();
  expect(externalRequests).toEqual([]);
});

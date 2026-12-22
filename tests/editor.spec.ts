import { readFile } from 'node:fs/promises';
import { expect, test, type Locator } from '@playwright/test';
import { strFromU8, unzipSync } from 'fflate';
import { configurationHash, exampleProject, parseProject, projectHash, serializeProject } from '../packages/project/index.ts';

// Preserve regression coverage for saved Road Runner projects after the default moves to Pedro.
test.beforeEach(async ({ page }) => {
  await page.route('**/api/project', route => route.fulfill({ json: exampleProject() }));
});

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
  await page.getByRole('tab', { name: /Drivetrain/ }).click();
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
  // The problems panel names the blocking issue in readable terms and links to it.
  await page.getByRole('button', { name: /blocks? export/ }).click();
  await expect(page.locator('.problems-list').getByText(/Review calibration after the geometry or hardware change/)).toBeVisible();
  await page.getByRole('button', { name: /Go to Drive calibration/ }).click();
  await expect(page.getByRole('tab', { name: /Tuning/ })).toHaveAttribute('aria-selected', 'true');
  await expect(page.locator('.issue-callout').getByText(/Review calibration after the geometry or hardware change/)).toBeVisible();

  await page.getByRole('tab', { name: /Localization/ }).click();
  await page.getByLabel('USB ports face').selectOption('DOWN');
  await expect(page.locator('[data-path="robot.imu.usbFacing"]').getByText(/Choose a direction perpendicular to the logo-facing direction/)).toBeVisible();
  await expect(page.getByText('Geometric preview', { exact: true })).toBeVisible();
  await page.getByLabel('USB ports face').selectOption('FORWARD');
  await page.getByRole('tab', { name: /Tuning/ }).click();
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
    'INTEGRATION.md', 'LICENSE', 'manifest.json', 'project.ftcplan.json', 'resolved-motion.json',
    ...['PlannedAuto.java', 'PlannedRobotConfig.java', 'PlannedRoute.java', 'PlannerMecanumDrive.java', 'TrackingWheelMath.java']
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

test('manually adds odometry wheels, derives offsets, saves and exports an active localizer', async ({ page }, info) => {
  const project = exampleProject();
  project.robot.localization.pods = [];
  await page.goto('/');
  await page.getByLabel('Load project file').setInputFiles({
    name: 'empty-odometry.ftcplan.json', mimeType: 'application/json', buffer: Buffer.from(serializeProject(project)),
  });
  await page.getByRole('button', { name: 'Robot inspector', exact: true }).click();
  await page.getByRole('tab', { name: /Localization/ }).click();
  await page.getByRole('button', { name: 'Add odometry wheel', exact: true }).click();
  await page.getByLabel('Odometry hardware-map name').fill('frontLeft');
  await page.getByLabel('Odometry offset x (in)').fill('2');
  await page.getByLabel('Odometry offset y (in)').fill('4');
  await page.getByLabel('Odometry rolling direction (deg)').fill('30');
  await page.getByLabel('Odometry counts per wheel rev').fill('8192');
  await page.getByLabel('Odometry encoder direction').selectOption('-1');
  const offset = page.getByTestId('odometry-rotation-offset');
  await expect.poll(async () => Number(await offset.innerText())).toBeCloseTo(1 - 2 * Math.sqrt(3), 6);
  await page.getByRole('tab', { name: /Drivetrain/ }).click();
  await page.getByLabel('Pose origin x (in)').fill('1');
  await page.getByRole('tab', { name: /Localization/ }).click();
  await expect.poll(async () => Number(await offset.innerText())).toBeCloseTo(0.5 - 2 * Math.sqrt(3), 6);
  await expect(page.getByLabel('Odometry offset x (in)')).toHaveValue('1');
  await page.getByRole('tab', { name: /Drivetrain/ }).click();
  await page.getByLabel('Pose origin x (in)').fill('0');
  await page.getByRole('tab', { name: /Localization/ }).click();
  await page.getByRole('button', { name: 'Add odometry wheel', exact: true }).click();
  await page.getByLabel('Odometry counts per wheel rev').fill('4096');
  await page.getByLabel('Odometry diameter (in)').fill('1.5');
  await expect(offset).toHaveText('-3');
  await page.getByRole('combobox', { name: 'Localization', exact: true }).selectOption('tracking-wheels');
  await page.getByRole('tab', { name: /Tuning/ }).click();
  await page.getByRole('button', { name: 'Record as assumed' }).click();
  const exportButton = page.getByRole('button', { name: /Export Java/ });
  await expect(exportButton).toBeEnabled();
  await page.getByRole('tab', { name: /Localization/ }).click();
  await page.getByLabel('Odometry rolling direction (deg)').fill('30');
  await expect(exportButton).toBeDisabled();
  await expect(page.locator('.issue-callout')).toContainText(/parallel|independent|span/i);
  await page.getByLabel('Odometry rolling direction (deg)').fill('90');
  await page.getByRole('button', { name: 'Add odometry wheel', exact: true }).click();
  await page.getByRole('button', { name: 'Remove wheel', exact: true }).click();
  await expect(page.getByRole('button', { name: 'Odometry wheel 3', exact: true })).toHaveCount(0);
  await page.getByRole('button', { name: 'Undo', exact: true }).click();
  await expect(page.getByRole('button', { name: 'Odometry wheel 3', exact: true })).toBeVisible();
  await page.getByRole('button', { name: 'Redo', exact: true }).click();
  await page.getByRole('tab', { name: /Tuning/ }).click();
  await page.getByRole('button', { name: 'Record as assumed' }).click();
  await expect(exportButton).toBeEnabled();
  const saveEvent = page.waitForEvent('download');
  await page.getByRole('button', { name: 'Save project', exact: true }).click();
  const save = await saveEvent;
  const savedBytes = await readFile(await save.path());
  const saved = parseProject(savedBytes.toString());
  expect(saved.robot.localization.type).toBe('tracking-wheels');
  expect(saved.robot.localization.pods).toHaveLength(2);
  expect(saved.robot.localization.pods[0].signedOffset).toBeCloseTo(1 - 2 * Math.sqrt(3), 8);
  await page.getByRole('tab', { name: /Localization/ }).click();
  await page.getByRole('button', { name: 'Remove wheel', exact: true }).click();
  await page.getByLabel('Load project file').setInputFiles({name:'restored.ftcplan.json',mimeType:'application/json',buffer:savedBytes});
  await expect(page.getByRole('button', { name: 'Odometry wheel 2', exact: true })).toBeVisible();
  const exportEvent = page.waitForEvent('download');
  await exportButton.click();
  const archive = unzipSync(await readFile(await (await exportEvent).path()));
  const prefix = 'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/ftcplan/';
  const config = strFromU8(archive[prefix + 'PlannedRobotConfig.java']);
  expect(config).toContain('USE_TRACKING_WHEELS = true');
  expect(config).toContain('POD_OFFSETS');
  expect(config).toContain('frontLeft');
  expect(archive[prefix + 'TrackingWheelMath.java']).toBeTruthy();
  expect(JSON.parse(strFromU8(archive['manifest.json'])).projectHash).toBe(projectHash(saved));
  await expect(page.getByText('Road Runner trajectory preview', {exact:true})).toBeVisible();
  await page.getByRole('tab', { name: /Localization/ }).click();
  await page.locator('aside.inspector').evaluate(panel => { panel.scrollTop = 0; });
  await page.setViewportSize({width:1440,height:1500});
  await page.screenshot({path:info.outputPath('odometry-inspector.png'),fullPage:true});
});

import { readFile } from 'node:fs/promises';
import { expect, test, type Page } from '@playwright/test';
import { strFromU8, unzipSync } from 'fflate';
import { parseProject, pedroExampleProject, projectHash, serializeProject } from '../packages/project/index.ts';

async function download(page: Page, button: RegExp) {
  const event = page.waitForEvent('download');
  await page.getByRole('button', { name: button }).click();
  return readFile(await (await event).path());
}
const prefix = 'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/ftcplan/';

test('default Pedro project edits smooth curves, plays, restores and exports real geometry', async ({ page, baseURL }, info) => {
  const errors: string[] = [], external: string[] = [];
  page.on('pageerror', error => errors.push(error.message));
  page.on('request', request => { if (new URL(request.url()).origin !== new URL(baseURL!).origin) external.push(request.url()); });
  await page.goto('/');
  await expect(page.getByLabel('Motion library')).toHaveValue('pedro-3.0');
  const ready = page.getByText('Pedro path preview', { exact: true });
  await expect(ready).toBeVisible();
  await expect(page.getByText(/Estimated playback timing/)).toBeVisible();
  await expect(page.getByText(/Review clearance on the physical field/)).toBeVisible();
  await page.getByRole('button', { name: /Bezier curve/ }).nth(1).click();
  await page.getByLabel('Control 1 Y (in)').fill('-28');
  await expect(page.locator('.issue-callout')).toContainText('tangents differ');
  await expect(page.getByRole('button', { name: /Bezier curve/ }).nth(1).locator('.count-badge')).toHaveText('1');
  await page.getByRole('button', { name: 'Smooth join', exact: true }).click();
  await expect(page.getByLabel('Control 1 Y (in)')).toHaveValue('-40');
  await expect(page.locator('.issue-callout', { hasText: 'tangents differ' })).toHaveCount(0);
  await page.getByLabel('Heading interpolation').selectOption('linear');
  await page.getByLabel('End heading (deg)').fill('90');
  await page.getByRole('button', { name: '+ Turn', exact: true }).click();
  await page.getByLabel('Turn angle (deg)').fill('390');
  await page.getByRole('button', { name: '+ Wait', exact: true }).click();
  await page.getByLabel('Wait duration (s)').fill('0.4');
  await expect(ready).toBeVisible();
  const timeline = page.getByRole('slider', { name: 'Playback timeline' });
  await page.getByRole('button', { name: 'Play', exact: true }).click();
  await expect.poll(async () => Number(await timeline.inputValue())).toBeGreaterThan(0.1);
  await page.getByRole('button', { name: 'Pause', exact: true }).click();
  const savedBytes = await download(page, /^Save project$/);
  const saved = parseProject(savedBytes.toString());
  expect(saved.routine.steps[3]).toEqual({ type: 'turn', angle: 390 * Math.PI / 180 });
  await page.getByLabel('Start X (in)').fill('-36');
  await page.getByLabel('Load project file').setInputFiles({ name: 'restored.ftcplan.json', mimeType: 'application/json', buffer: savedBytes });
  await expect(page.getByLabel('Start X (in)')).toHaveValue('-48');
  const archive = unzipSync(await download(page, /Export full robot setup/));
  expect(Object.keys(archive)).toEqual(expect.arrayContaining([prefix + 'PlannerHeadingControl.java', prefix + 'PlannerDriveRamp.java', prefix + 'PlannerSensorCheck.java']));
  expect(strFromU8(archive[prefix + 'PlannedPedroRoute.java'])).toContain('new CompoundPath');
  expect(strFromU8(archive[prefix + 'PlannedPedroRoute.java'])).toContain('.linear(0.0, 1.5707963267948966)');
  expect(strFromU8(archive[prefix + 'PlannedPedroConfig.java'])).toContain('USE_TRACKING_WHEELS = false');
  expect(JSON.parse(strFromU8(archive['manifest.json'])).projectHash).toBe(projectHash(saved));
  await page.getByRole('button', { name: /Bezier curve/ }).nth(1).click();
  await page.locator('aside.inspector').evaluate(panel => { panel.scrollTop = 0; });
  await page.screenshot({ path: info.outputPath('pedro-biobuzz-editor.png'), fullPage: true });
  // New curve controls remain usable at narrow and tablet layouts.
  for (const width of [320, 768, 1024]) {
    await page.setViewportSize({ width, height: 1000 });
    await expect(page.getByLabel('Control 1 X (in)')).toBeVisible();
    expect(await page.evaluate(() => document.documentElement.scrollWidth)).toBe(width);
  }
  expect(errors).toEqual([]); expect(external).toEqual([]);
});

test('Pedro uses manually configured arbitrary odometry offsets and independent tuning', async ({ page }, info) => {
  await page.goto('/');
  await page.getByLabel('Load project file').setInputFiles({ name: 'odometry-test.ftcplan.json',
    mimeType: 'application/json', buffer: Buffer.from(serializeProject(pedroExampleProject())) });
  await expect(page.getByText('Pedro path preview', { exact: true })).toBeVisible();
  await page.getByRole('button', { name: 'Robot inspector', exact: true }).click();
  await page.getByRole('tab', { name: /Localization/ }).click();
  // Existing example pods are inactive and unknown until their encoder scale is supplied.
  await page.getByRole('button', { name: 'Odometry wheel 1', exact: true }).click();
  await page.getByLabel('Odometry pod name').fill('parallel');
  await page.getByLabel('Odometry hardware-map name').fill('frontLeft');
  await page.getByLabel('Odometry offset x (in)').fill('2');
  await page.getByLabel('Odometry offset y (in)').fill('4');
  await page.getByLabel('Odometry rolling direction (deg)').fill('30');
  await page.getByLabel('Odometry counts per wheel rev').fill('8192');
  await page.getByLabel('Odometry encoder direction').selectOption('-1');
  await expect.poll(async () => Number(await page.getByTestId('odometry-rotation-offset').innerText())).toBeCloseTo(1 - 2 * Math.sqrt(3), 6);
  await page.getByRole('button', { name: 'Odometry wheel 2', exact: true }).click();
  await page.getByLabel('Odometry counts per wheel rev').fill('4096');
  await page.getByLabel('Odometry diameter (in)').fill('1.5');
  await page.getByRole('combobox', { name: 'Localization', exact: true }).selectOption('tracking-wheels');
  const exportButton = page.getByRole('button', { name: /Export full robot setup/ });
  await expect(exportButton).toBeDisabled();
  await expect(page.getByText('Calibration stale', { exact: true })).toBeVisible();
  await page.getByRole('tab', { name: /Tuning/ }).click();
  await page.getByRole('button', { name: 'Record Pedro as assumed' }).click();
  await expect(exportButton).toBeEnabled();
  await page.getByLabel('Raw heading P (power/rad)', { exact: true }).fill('2');
  await expect(exportButton).toBeDisabled();
  await page.getByRole('button', { name: 'Record Pedro as assumed' }).click();
  const archive = unzipSync(await download(page, /Export full robot setup/));
  const config = strFromU8(archive[prefix + 'PlannedPedroConfig.java']);
  expect(config).toContain('USE_TRACKING_WHEELS = true');
  expect(config).toContain('HEADING_P = 2.0');
  expect(config).toContain('POD_NAMES = new String[]{"parallel",');
  expect(config).toContain('POD_SOURCE_NAMES = new String[]{"frontLeft",');
  expect(config).toContain('POD_DIRECTIONS = new int[]{-1, 1}');
  expect(strFromU8(archive[prefix + 'PlannerPedroLocalizer.java'])).toContain('trackingMath.solve(distances, rotation)');
  await expect(page.getByText('Pedro path preview', { exact: true })).toBeVisible();
  await page.getByRole('tab', { name: /Localization/ }).click();
  await page.getByLabel('Odometry rolling direction (deg)').fill('30');
  await expect(exportButton).toBeDisabled();
  await expect(page.locator('.issue-callout')).toContainText(/parallel|independent|span/i);
  await page.getByLabel('Odometry rolling direction (deg)').fill('90');
  await page.getByRole('tab', { name: /Tuning/ }).click();
  await page.getByRole('button', { name: 'Record Pedro as assumed' }).click();
  await page.getByRole('tab', { name: /Localization/ }).click();
  await page.locator('aside.inspector').evaluate(panel => { panel.scrollTop = 0; });
  await page.screenshot({ path: info.outputPath('pedro-odometry-inspector.png'), fullPage: true });
});

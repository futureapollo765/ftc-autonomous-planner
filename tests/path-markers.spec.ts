import { expect, test, type Locator, type Page } from '@playwright/test';
import { readFile } from 'node:fs/promises';
import { parseProject, pedroExampleProject, type Project } from '../packages/project/index.ts';
import { createDevice } from '../packages/project/devices.ts';
import { markerPaths, pathMarkerPosition } from '../packages/geometry/markers.ts';
import type { CompilationResult } from '../packages/planning/index.ts';

function markerProject(): Project {
  const project = pedroExampleProject();
  project.robot.devices = [{ ...createDevice(project, 'intake'), enabled: true, hardwareName: 'intake' }];
  project.routine = { start: { x: -40, y: -20, heading: 0 }, steps: [
    { type: 'line', x: 0, y: -20 }, { type: 'line', x: 0, y: 20 },
  ] };
  return project;
}

async function fieldPoint(canvas: Locator, x: number, y: number, handle: boolean | number = false) {
  await canvas.scrollIntoViewIfNeeded();
  const bounds = await canvas.boundingBox();
  if (!bounds) throw new Error('Field canvas is not visible');
  const lift = Math.max(22, 16 * 800 / bounds.width);
  return { x: bounds.x + bounds.width * (400 + x * 680 / 144) / 800,
    y: bounds.y + bounds.height * (400 - y * 680 / 144 - lift * Number(handle)) / 800 };
}

async function openProject(page: Page, project: Project) {
  await page.route('**/api/project', route => route.fulfill({ json: project }));
  await page.route('**/api/preview', route => route.fulfill({ status: 503, json: { error: 'Preview intentionally unavailable for path editing test.' } }));
  await page.goto('/');
  return page.getByRole('img', { name: 'Autonomous field editor' });
}

test('place and drag a path action across moves with one undo and keyboard positioning', async ({ page }, info) => {
  const errors: string[] = [];
  page.on('pageerror', error => errors.push(error.message));
  const canvas = await openProject(page, markerProject());
  await page.getByRole('button', { name: 'Place device action', exact: true }).click();
  const placement = await fieldPoint(canvas, -20, -20);
  await page.mouse.click(placement.x, placement.y);
  const position = page.getByLabel('Position along move (%)');
  await expect(position).toHaveValue('50');
  await expect(page.getByLabel('Attached move')).toHaveValue('0');

  const from = await fieldPoint(canvas, -20, -20, true);
  const to = await fieldPoint(canvas, 0, 0, true);
  await page.mouse.move(from.x, from.y);
  await page.mouse.down();
  await page.mouse.move(to.x, to.y, { steps: 10 });
  // Live dragging is temporary; persistence and the undo history change once on release.
  await expect(page.getByLabel('Attached move')).toHaveValue('0');
  await page.mouse.up();
  await expect(page.getByLabel('Attached move')).toHaveValue('1');
  await expect.poll(async () => Number(await position.inputValue())).toBeCloseTo(50, 1);
  await page.getByRole('button', { name: 'Undo', exact: true }).click();
  await expect(page.getByLabel('Attached move')).toHaveValue('0');
  await expect(position).toHaveValue('50');
  await expect(page.getByRole('button', { name: /^Path action:/ })).toHaveCount(1);

  await canvas.focus();
  await page.keyboard.press('ArrowRight');
  await expect(position).toHaveValue('51');
  await page.keyboard.press('Shift+ArrowRight');
  await expect(position).toHaveValue('56');
  await page.keyboard.press('End');
  await expect(position).toHaveValue('100');
  // A marker at a waypoint does not obstruct moving the waypoint itself.
  const endpoint = await fieldPoint(canvas, 0, -20);
  const moved = await fieldPoint(canvas, 8, -20);
  await page.mouse.move(endpoint.x, endpoint.y);
  await page.mouse.down();
  await page.mouse.move(moved.x, moved.y, { steps: 6 });
  await page.mouse.up();
  await expect.poll(async () => Number(await page.getByLabel('Target X (in)').inputValue())).toBeCloseTo(8, 1);
  await page.getByRole('button', { name: /^Path action:/ }).click();
  await expect(position).toHaveValue('100');
  await page.getByLabel('Power (%)', { exact: true }).fill('40');
  await page.getByRole('button', { name: 'Place device action', exact: true }).click();
  const sharedEndpoint = await fieldPoint(canvas, 8, -20);
  await page.mouse.click(sharedEndpoint.x, sharedEndpoint.y);
  await expect(page.getByRole('button', { name: /^Path action:/ })).toHaveCount(2);
  // Coincident anchors use separate stacked handles, including on a small canvas.
  for (const width of [1440, 320]) {
    await page.setViewportSize({ width, height: 1000 });
    const first = await fieldPoint(canvas, 8, -20, 1);
    await page.mouse.click(first.x, first.y);
    await expect(page.getByLabel('Power (%)', { exact: true })).toHaveValue('40');
    const second = await fieldPoint(canvas, 8, -20, 2);
    await page.mouse.click(second.x, second.y);
    await expect(page.getByLabel('Power (%)', { exact: true })).toHaveValue('0');
  }
  await canvas.screenshot({ path: info.outputPath('path-action-placement.png') });
  expect(errors).toEqual([]);
});

test('curve actions follow handle edits without preview and cancelled drags leave them unchanged', async ({ page }, info) => {
  const project = markerProject();
  project.routine = { start: { x: -40, y: 0, heading: 0 }, steps: [{
    type: 'bezier', x: 40, y: 0, control1: { x: -20, y: 0 }, control2: { x: 20, y: 0 }, headingMode: 'constant',
    markers: [{ id: 'marker-1', progress: .5, deviceId: project.robot.devices![0].id, command: 'power', value: .7 }],
  }] };
  const canvas = await openProject(page, project);
  await expect(page.getByText('Curve marker positions are approximate until a fresh preview is available.')).toBeVisible();
  await page.getByRole('button', { name: /Bezier curve/ }).click();
  const from = await fieldPoint(canvas, -20, 0);
  const to = await fieldPoint(canvas, -20, 30);
  await page.mouse.move(from.x, from.y);
  await page.mouse.down();
  await page.mouse.move(to.x, to.y, { steps: 8 });
  await page.mouse.up();
  await expect.poll(async () => Number(await page.getByLabel('Control 1 Y (in)').inputValue())).toBeCloseTo(30, 1);
  const step = project.routine.steps[0];
  if (step.type !== 'bezier') throw new Error('Expected Bezier fixture');
  step.control1.y = Number(await page.getByLabel('Control 1 Y (in)').inputValue());
  const anchor = pathMarkerPosition(markerPaths(project), 0, .5)!;
  const marker = await fieldPoint(canvas, anchor.x, anchor.y, true);
  await page.mouse.click(marker.x, marker.y);
  await expect(page.getByLabel('Position along move (%)')).toHaveValue('50');
  await page.mouse.move(marker.x, marker.y);
  await page.mouse.down();
  const end = await fieldPoint(canvas, 40, 0, true);
  await page.mouse.move(end.x, end.y, { steps: 8 });
  await page.keyboard.press('Escape');
  await page.mouse.up();
  await expect(page.getByLabel('Position along move (%)')).toHaveValue('50');
  await canvas.screenshot({ path: info.outputPath('path-action-curve-fallback.png') });
});

test('converts a stopped action to a moving action, previews its real event and restores its saved attachment', async ({ page }, info) => {
  const errors: string[] = [];
  page.on('pageerror', error => errors.push(error.message));
  const project = markerProject();
  project.routine.steps = [
    { type: 'device', deviceId: project.robot.devices![0].id, command: 'power', value: .6 },
    { type: 'line', x: 0, y: -20 }, { type: 'line', x: 40, y: -20 },
  ];
  await page.route('**/api/project', route => route.fulfill({ json: project }));
  await page.goto('/');
  await page.getByRole('button', { name: /Device: Intake/ }).click();
  await page.getByRole('button', { name: 'Place on path instead', exact: true }).click();
  const canvas = page.getByRole('img', { name: 'Autonomous field editor' });
  const point = await fieldPoint(canvas, -20, -20);
  const compiled = page.waitForResponse(response => response.url().endsWith('/api/preview') &&
    response.request().postDataJSON()?.routine.steps[0]?.markers?.length === 1);
  await page.mouse.click(point.x, point.y);
  const response = await compiled;
  expect(response.ok()).toBe(true);
  const result = await response.json() as CompilationResult;
  await expect(page.getByText('Pedro path preview', { exact: true })).toBeVisible();
  await expect(page.getByLabel('Attached move')).toHaveValue('0');
  await expect(page.getByLabel('Power (%)', { exact: true })).toHaveValue('60');
  await expect(page.getByRole('button', { name: /Device: Intake/ })).toHaveCount(0);
  expect(result.phases.filter(phase => phase.type === 'trajectory')).toHaveLength(1);
  expect(result.motionPaths?.map(path => path.stepIndex)).toEqual([0, 1]);
  const event = result.deviceEvents![0];
  expect(event.markerId).toBe('marker-1');
  expect(event.time).toBeGreaterThan(0);
  expect(event.time).toBeLessThan(result.duration);
  const timeline = page.getByRole('slider', { name: 'Playback timeline' });
  const seek = (time: number) => timeline.evaluate((element, value) => {
    Object.getOwnPropertyDescriptor(HTMLInputElement.prototype, 'value')!.set!.call(element, String(value));
    element.dispatchEvent(new Event('input', { bubbles: true }));
  }, time);
  const device = page.getByTestId('device-state-device-1');
  await seek(event.time / 2);
  await expect(device).toContainText('Stopped');
  await seek(event.time + (result.duration - event.time) / 4);
  await expect(device).toContainText('60% power');
  const pose = await page.locator('.pose-readout').innerText();
  await seek(event.time + (result.duration - event.time) / 2);
  await expect(device).toContainText('60% power');
  await expect(page.locator('.pose-readout')).not.toHaveText(pose);
  await timeline.press('End');
  await expect(device).toContainText('Stopped on completion');

  const download = page.waitForEvent('download');
  await page.getByRole('button', { name: 'Save project', exact: true }).click();
  const bytes = await readFile(await (await download).path());
  const saved = parseProject(bytes.toString());
  expect(saved.routine.steps.map(step => step.type)).toEqual(['line', 'line']);
  const savedMove = saved.routine.steps[0];
  expect('x' in savedMove && savedMove.markers?.[0]).toMatchObject({ id: 'marker-1',
    deviceId: 'device-1', command: 'power', value: .6 });
  expect('x' in savedMove && savedMove.markers?.[0].progress).toBeCloseTo(.5, 6);
  await page.getByLabel('Position along move (%)').fill('80');
  await page.getByLabel('Load project file').setInputFiles({ name: 'path-actions.ftcplan.json', mimeType: 'application/json', buffer: bytes });
  await page.getByRole('button', { name: /^Path action:/ }).click();
  await expect(page.getByLabel('Position along move (%)')).toHaveValue('50');
  await expect(page.getByLabel('Power (%)', { exact: true })).toHaveValue('60');
  for (const width of [320, 768]) {
    await page.setViewportSize({ width, height: 1000 });
    await page.evaluate(() => window.scrollTo(0, 0));
    await page.getByLabel('Power (%)', { exact: true }).scrollIntoViewIfNeeded();
    await expect(page.getByLabel('Position along move (%)')).toBeVisible();
    expect(await page.evaluate(() => document.documentElement.scrollWidth)).toBe(width);
    await page.screenshot({ path: info.outputPath(`path-action-${width}.png`), fullPage: width === 320 });
  }
  expect(errors).toEqual([]);
});

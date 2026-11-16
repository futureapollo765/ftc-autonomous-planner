import { expect, test, type Locator, type Page } from '@playwright/test';
import { pedroExampleProject } from '../packages/project/index.ts';

async function dragFieldPoint(page: Page, canvas: Locator, from: [number, number], to: [number, number]) {
  await canvas.scrollIntoViewIfNeeded();
  const bounds = await canvas.boundingBox();
  if (!bounds) throw new Error('Field canvas is not visible');
  const screen = ([x, y]: [number, number]) => ({
    x: bounds.x + bounds.width * (400 + x * 680 / 144) / 800,
    y: bounds.y + bounds.height * (400 - y * 680 / 144) / 800,
  });
  const start = screen(from), end = screen(to);
  await page.mouse.move(start.x, start.y);
  await page.mouse.down();
  await page.mouse.move(end.x, end.y, { steps: 8 });
  await page.mouse.up();
}

test('Bezier handles and attached endpoint handles stay editable without a compiled preview', async ({ page }, info) => {
  const errors: string[] = [];
  page.on('pageerror', error => errors.push(error.message));
  await page.route('**/api/project', route => route.fulfill({ json: pedroExampleProject() }));
  await page.route('**/api/preview', route => route.fulfill({ status: 503, json: { error: 'Preview intentionally unavailable for the canvas editing test.' } }));
  await page.goto('/');
  const canvas = page.getByRole('img', { name: 'Autonomous field editor' });
  const curves = page.getByRole('button', { name: /Bezier curve/ });
  await curves.nth(1).click();
  await expect(page.getByLabel('Control 1 Y (in)')).toHaveValue('-40');
  await dragFieldPoint(page, canvas, [32, -40], [32, -28]);
  await expect.poll(async () => Number(await page.getByLabel('Control 1 Y (in)').inputValue())).toBeCloseTo(-28, 1);
  await expect(page.getByLabel('Target X (in)')).toHaveValue('48');
  await expect(page.getByLabel('Control 2 Y (in)')).toHaveValue('-32');

  // Moving the shared waypoint translates both attached handles, preserving their vectors.
  await dragFieldPoint(page, canvas, [16, -40], [24, -36]);
  await expect.poll(async () => Number(await page.getByLabel('Target X (in)').inputValue())).toBeCloseTo(24, 1);
  await expect.poll(async () => Number(await page.getByLabel('Control 2 X (in)').inputValue())).toBeCloseTo(8, 1);
  await expect.poll(async () => Number(await page.getByLabel('Control 2 Y (in)').inputValue())).toBeCloseTo(-36, 1);
  await curves.nth(1).click();
  await expect.poll(async () => Number(await page.getByLabel('Control 1 X (in)').inputValue())).toBeCloseTo(40, 1);
  await expect.poll(async () => Number(await page.getByLabel('Control 1 Y (in)').inputValue())).toBeCloseTo(-24, 1);
  await page.getByRole('button', { name: 'Undo', exact: true }).click();
  await expect(page.getByLabel('Control 1 X (in)')).toHaveValue('32');
  await expect.poll(async () => Number(await page.getByLabel('Control 1 Y (in)').inputValue())).toBeCloseTo(-28, 1);

  await page.getByText('Field & display', { exact: true }).click();
  await expect(page.getByLabel('Field map')).toHaveValue('biobuzz-2026');
  await page.getByLabel('Field map').selectOption('grid');
  await page.getByLabel('Field map').selectOption('biobuzz-2026');
  await canvas.screenshot({ path: info.outputPath('biobuzz-bezier-handles.png') });
  expect(errors).toEqual([]);
});

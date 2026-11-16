import { expect, test, type Locator } from '@playwright/test'
import { pedroExampleProject } from '../packages/project/index.ts'

async function devicePoint(canvas: Locator, x: number, y: number) {
  const bounds = await canvas.boundingBox()
  if (!bounds) throw new Error('Chassis diagram is not visible')
  const { geometry, localization } = pedroExampleProject().robot
  const extent = (axis: 'x' | 'y') => Math.max(
    axis === 'x' ? geometry.length : geometry.width,
    ...Object.values(geometry.wheels).map(wheel => 2 * (Math.abs(wheel[axis]) + wheel.diameter / 2)),
    ...localization.pods.map(pod => 2 * (Math.abs(pod[axis]) + pod.diameter / 2)),
  )
  const scale = Math.min(bounds.width * .66 / extent('y'), bounds.height * .72 / extent('x'))
  return { x: bounds.x + bounds.width / 2 - y * scale, y: bounds.y + bounds.height / 2 - x * scale }
}

test('configures a flywheel and places its chassis marker with pointer and keyboard', async ({ page }, info) => {
  const errors: string[] = []
  page.on('pageerror', error => errors.push(error.message))
  await page.route('**/api/project', route => route.fulfill({ json: pedroExampleProject() }))
  await page.route('**/api/preview', route => route.fulfill({ status: 503, json: { error: 'Preview unavailable for the independent device editing check.' } }))
  await page.goto('/')
  await page.getByRole('button', { name: 'Robot inspector', exact: true }).click()
  await page.getByLabel('Device preset').selectOption('flywheel')
  await page.getByRole('button', { name: 'Add device', exact: true }).click()
  await expect(page.getByLabel('Enable device', { exact: true })).not.toBeChecked()
  await expect(page.getByLabel('Device hardware-map name')).toHaveValue('')
  await expect(page.getByLabel('Motor control')).toHaveValue('velocity')
  await page.getByLabel('Device hardware-map name').fill('flywheel')
  await page.getByRole('combobox', { name: 'Device direction', exact: true }).selectOption('-1')
  await page.getByLabel('Decoded counts per mechanism rev').fill('28')
  await page.getByLabel('Maximum speed (RPM)').fill('6000')
  await page.getByLabel('Use custom velocity PIDF').check()
  await page.getByLabel('Velocity P', { exact: true }).fill('10')
  await page.getByLabel('Velocity F', { exact: true }).fill('12')
  await page.getByLabel('Enable device', { exact: true }).check()
  await expect(page.getByRole('button', { name: /Export Java/ })).toBeEnabled()
  await page.getByLabel('Device offset x (in)').fill('3')
  await page.getByLabel('Device offset y (in)').fill('2')
  await page.getByLabel('Device orientation (deg)').fill('45')
  const canvas = page.getByRole('img', { name: /Top-down chassis/ })
  await canvas.focus()
  await page.keyboard.press('ArrowUp')
  await expect(page.getByLabel('Device offset x (in)')).toHaveValue('3.25')
  await page.keyboard.press('Shift+ArrowRight')
  await expect(page.getByLabel('Device offset y (in)')).toHaveValue('1')
  await canvas.scrollIntoViewIfNeeded()
  const from = await devicePoint(canvas, 3.25, 1)
  const to = await devicePoint(canvas, 5.25, 3)
  await page.mouse.move(from.x + 2, from.y + 2)
  await page.mouse.down()
  await page.mouse.move(to.x + 2, to.y + 2, { steps: 8 })
  await page.mouse.up()
  await expect.poll(async () => Number(await page.getByLabel('Device offset x (in)').inputValue())).toBeCloseTo(5.25, 2)
  await expect.poll(async () => Number(await page.getByLabel('Device offset y (in)').inputValue())).toBeCloseTo(3, 2)
  await page.getByRole('button', { name: 'Undo', exact: true }).click()
  await expect(page.getByLabel('Device offset x (in)')).toHaveValue('3.25')
  await expect(page.getByLabel('Device offset y (in)')).toHaveValue('1')
  await page.setViewportSize({ width: 1440, height: 1400 })
  await page.locator('aside.inspector').evaluate(panel => { panel.scrollTop = 0 })
  await page.screenshot({ path: info.outputPath('device-inspector.png'), fullPage: true })
  for (const width of [320, 768, 1024]) {
    await page.setViewportSize({ width, height: 1200 })
    expect(await page.evaluate(() => document.documentElement.scrollWidth)).toBe(width)
  }
  expect(errors).toEqual([])
})

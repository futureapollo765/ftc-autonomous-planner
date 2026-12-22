import { expect, test, type Page } from '@playwright/test';
import { readFile } from 'node:fs/promises';
import { strFromU8, unzipSync } from 'fflate';
import { calibrationBasis, exampleProject, parseProject, pedroExampleProject, serializeProject } from '../packages/project/index.ts';
import { createDevice } from '../packages/project/devices.ts';
import { exportBundle } from '../packages/export/index.ts';
import { createProgramFixtures } from '../fixtures/pedro/project.ts';

async function download(page: Page, button: string) {
  const pending = page.waitForEvent('download');
  await page.getByRole('button', { name: button, exact: true }).click();
  return readFile(await (await pending).path());
}

test('two motor outputs can share their encoder inputs with tracking pods', async ({page}) => {
  const [project] = createProgramFixtures();
  project.name = 'Shared Encoder Test';
  project.robot.actuatorGroups = [];
  project.robot.devices = [];
  for (const [index, pod] of project.robot.localization.pods.entries()) {
    const motor = createDevice(project, 'motor');
    const hardwareName = 'output' + (index + 1);
    project.robot.devices.push({...motor, label:hardwareName, hardwareName, enabled:true, hub:'Hub A', port:index});
    pod.encoderSource = {hardwareName, hub:'Hub A', channel:index};
  }
  project.pedroCalibration!.basis = calibrationBasis(project);
  await page.goto('./');
  await page.getByLabel('Load project file').setInputFiles({
    name:'shared-encoders.ftcplan.json', mimeType:'application/json', buffer:Buffer.from(serializeProject(project)),
  });
  await expect(page.getByLabel('Program title')).toHaveValue(project.name);
  await expect(page.getByRole('region', {name:'Problems'})).toContainText('Ready to export');
  await page.getByRole('button', {name:'Robot inspector', exact:true}).click();
  for (const pod of project.robot.localization.pods) {
    await expect(page.locator('.hardware-map')).toContainText('Encoder for ' + pod.name);
  }
  const setupButton = page.getByRole('button', {name:'Export full robot setup', exact:true});
  const javaButton = page.getByRole('button', {name:'Export Pedro route (.java)', exact:true});
  await page.getByRole('button', {name:'Open output2 settings', exact:true}).click();
  await page.getByLabel('Device motor port').fill('0');
  await expect(page.getByLabel('Device motor port')).toHaveAttribute('aria-invalid','true');
  await expect(setupButton).toBeDisabled();
  await expect(javaButton).toBeDisabled();
  await page.getByLabel('Device motor port').fill('1');
  await expect(javaButton).toBeEnabled();
  const license = await readFile(new URL('../LICENSE', import.meta.url), 'utf8');
  const href = await page.locator('link[rel="license"][href$="/LICENSE.txt"]').getAttribute('href');
  const published = await page.request.get(new URL(href!, page.url()).href);
  expect(await published.text()).toBe(license);
  const java = (await download(page, 'Export Pedro route (.java)')).toString();
  expect(java).toContain('class SharedEncoderTest extends PlannedPedroAuto');
  expect(java.split(license)).toHaveLength(2);
  const zip = unzipSync(await download(page, 'Export full robot setup'));
  const restored = parseProject(strFromU8(zip['project.ftcplan.json']));
  expect(restored.robot.localization.pods).toEqual(project.robot.localization.pods);
  const configPath = Object.keys(zip).find(name => name.endsWith('/PlannedPedroConfig.java'))!;
  expect(strFromU8(zip[configPath])).toContain('POD_SOURCE_NAMES = new String[]{"output1", "output2"}');
});
const key = 'ftc-autonomous-planner:draft:v1:/ftc-autonomous-planner/';

test('Pages runs from static assets, restores drafts and saves portable files without API calls', async ({ page }, info) => {
  const requests: string[] = [], errors: string[] = [];
  page.on('request', request => requests.push(`${request.method()} ${request.url()}`));
  page.on('pageerror', error => errors.push(error.message));
  await page.goto('./');
  await expect(page.getByText('Browser path preview', { exact: true })).toBeVisible();
  await expect(page.getByText('Draft saved in this browser.', { exact: true })).toBeVisible();
  await page.getByLabel('Program title').fill('Shared competition plan');
  await page.getByRole('button', { name: '+ Line', exact: true }).click();
  await page.getByLabel('Target X (in)', { exact: true }).fill('35');
  const saved = await download(page, 'Save project');
  const project = parseProject(saved.toString());
  expect(project.name).toBe('Shared competition plan');
  await page.reload();
  await expect(page.getByLabel('Program title')).toHaveValue(project.name);
  await expect(page.getByText('Browser path preview', { exact: true })).toBeVisible();
  // Project files remain usable with networking blocked after the application loads.
  await page.route('**/*', route => route.abort());
  await page.getByLabel('Program title').fill('Temporary edit');
  await page.getByLabel('Load project file').setInputFiles({ name: 'shared.ftcplan.json', mimeType: 'application/json', buffer: saved });
  await expect(page.getByLabel('Program title')).toHaveValue(project.name);
  expect(requests.some(request => /\/api\//.test(request))).toBe(false);
  expect(requests.every(request => request.startsWith('GET '))).toBe(true);
  expect(errors).toEqual([]);
  await page.setViewportSize({ width: 320, height: 1000 });
  await page.screenshot({ path: info.outputPath('pages-mobile.png'), fullPage: true });
  const overflow = await page.evaluate(() => [...document.querySelectorAll('*')].filter(element => element.getBoundingClientRect().right > innerWidth + 1).map(element => ({ tag: element.tagName, className: element.className, width: element.getBoundingClientRect().width, right: element.getBoundingClientRect().right })));
  expect(overflow).toEqual([]);
});

test('Pages preserves marker playback and downloads exactly the same Java bundles as the local app', async ({ page }) => {
  const errors: string[] = []; page.on('pageerror', error => errors.push(error.message));
  await page.goto('./');
  for (const project of [pedroExampleProject(), exampleProject()]) {
    const intake = createDevice(project, 'intake'); intake.enabled = true; intake.hardwareName = 'intake';
    project.robot.devices = [intake];
    project.routine = { start: { x: 0, y: 0, heading: 0 }, steps: [{ type: 'line', x: 36, y: 0, markers: [
      { id: 'collect', progress: .25, deviceId: intake.id, command: 'power', value: .65 },
    ] }, { type: 'line', x: 60, y: 0 }] };
    await page.getByLabel('Load project file').setInputFiles({ name: 'online.ftcplan.json', mimeType: 'application/json', buffer: Buffer.from(serializeProject(project)) });
    await expect(page.getByRole('button', { name: /^Path action:/ })).toHaveCount(1);
    await expect(page.getByLabel('Motion library')).toHaveValue(project.exportTarget);
    await expect(page.getByText('Browser path preview', { exact: true })).toBeVisible();
    const timeline = page.getByRole('slider', { name: 'Playback timeline' });
    await expect(timeline).toBeEnabled();
    await expect(timeline).toHaveAttribute('max', String(60 / project.limits.maxWheelVel));
    await timeline.scrollIntoViewIfNeeded();
    const bounds = await timeline.boundingBox();
    if (!bounds) throw new Error('Playback timeline is not visible');
    await timeline.click({ position: { x: bounds.width / 2, y: bounds.height / 2 } });
    await expect(page.getByTestId(`device-state-${intake.id}`)).toContainText('65% power');
    const bytes = await download(page, project.exportTarget === 'pedro-3.0' ? 'Export full robot setup' : 'Export Java ↗');
    const actual = Object.fromEntries(Object.entries(unzipSync(bytes)).map(([name, value]) => [name, strFromU8(value)]));
    expect(actual).toEqual(await exportBundle(project));
    expect(actual.LICENSE).toBe(await readFile(new URL('../LICENSE', import.meta.url), 'utf8'));
    for (const [name, source] of Object.entries(actual)) {
      if (name.endsWith('.java')) expect(source.split(actual.LICENSE), name).toHaveLength(2);
    }
  }
  expect(errors).toEqual([]);
});

test('imported Pedro tuning retains signed double precision through editing, saving, reopening and export', async ({ page }) => {
  const fixture = pedroExampleProject();
  fixture.name = 'Precision round trip';
  const calibration = fixture.pedroCalibration!;
  calibration.forwardSecondaryP = 1 / 17;
  calibration.strafeLinearBrake = -1 / 37;
  calibration.headingQuadraticBrake = -1 / 53;
  calibration.provenance = 'measured';
  await page.goto('./');
  const input = page.getByLabel('Load project file');
  await input.setInputFiles({ name: 'precision.ftcplan.json', mimeType: 'application/json', buffer: Buffer.from(serializeProject(fixture)) });
  await expect(page.getByLabel('Program title')).toHaveValue(fixture.name);
  await page.getByRole('button', { name: 'Robot inspector', exact: true }).click();
  await page.getByRole('tab', { name: /Tuning/ }).click();
  for (const [field, value] of Object.entries(calibration)) {
    if (typeof value === 'number') {
      await expect(page.locator(`[data-path="pedroCalibration.${field}"] input`)).toHaveValue(String(value));
    }
  }
  const fit = page.getByLabel('Heading quadratic brake (s²/rad)', { exact: true });
  await fit.fill('-0.01');
  await fit.fill(String(calibration.headingQuadraticBrake));
  await page.getByRole('button', { name: 'Record Pedro as measured', exact: true }).click();
  const profileId = page.getByLabel('Saved calibration profile ID');
  await profileId.fill('1-invalid');
  await expect(page.getByRole('button', {name: 'Export full robot setup'})).toBeDisabled();
  await profileId.fill('bench-test');
  fixture.pedroRuntime = {savedProfileId: 'bench-test'};
  const bytes = await download(page, 'Save project');
  expect(parseProject(bytes.toString())).toEqual(fixture);
  await page.reload();
  await input.setInputFiles({ name: 'precision.ftcplan.json', mimeType: 'application/json', buffer: bytes });
  const archive = unzipSync(await download(page, 'Export full robot setup'));
  expect(parseProject(strFromU8(archive['project.ftcplan.json']))).toEqual(fixture);
  const local = await exportBundle(fixture);
  expect(Object.keys(archive).sort()).toEqual(Object.keys(local).sort());
  for (const [file, source] of Object.entries(local)) expect(strFromU8(archive[file])).toBe(source);
});

test('Pages handles denied storage and damaged drafts without losing downloadable projects', async ({ page }) => {
  await page.addInitScript(() => {
    Storage.prototype.setItem = () => { throw new DOMException('Storage disabled', 'QuotaExceededError'); };
  });
  await page.goto('./');
  await expect(page.getByText('Browser storage is full or unavailable. Use Save project to keep a file.', { exact: true })).toBeVisible();
  expect(parseProject((await download(page, 'Save project')).toString()).name).toBeTruthy();
});

test('Pages preserves malformed drafts and detects updates from another tab', async ({ page, context }) => {
  await page.goto('./');
  await page.evaluate(storageKey => localStorage.setItem(storageKey, 'damaged project'), key);
  await page.reload();
  await expect(page.getByText('The saved draft could not be opened. Download it before replacing it.', { exact: true })).toBeVisible();
  expect((await download(page, 'Download saved draft')).toString()).toBe('damaged project');
  await page.getByRole('button', { name: 'Use current project as draft', exact: true }).click();
  await expect(page.getByText('Draft saved in this browser.', { exact: true })).toBeVisible();
  const other = await context.newPage(); await other.goto('./');
  await other.getByLabel('Program title').fill('Changed in another tab');
  await expect(page.getByText('Another tab changed the saved draft. Save a project file before replacing it.', { exact: true })).toBeVisible();
  await page.getByLabel('Program title').fill('Keep this tab as a file');
  await other.reload();
  await expect(other.getByLabel('Program title')).toHaveValue('Changed in another tab');
  expect(parseProject((await download(page, 'Save project')).toString()).name).toBe('Keep this tab as a file');
  await page.getByLabel('Load project file').setInputFiles({ name: 'too-large.json', mimeType: 'application/json', buffer: Buffer.alloc(20_000_001, 32) });
  await expect(page.getByText(/Choose a project file smaller than 20 MB/)).toBeVisible();
  await expect(page.getByLabel('Program title')).toHaveValue('Keep this tab as a file');
});

test('edits individual move speeds, travel targets and waypoint waits in the published planner', async ({page}) => {
  const project = pedroExampleProject();
  project.routine = {start: {x: 0, y: 0, heading: 0}, steps: [
    {type: 'line', x: 20, y: 0}, {type: 'line', x: 44, y: 0},
  ]};
  project.limits.maxWheelVel = 30;
  await page.goto('./');
  await page.getByLabel('Load project file').setInputFiles({
    name: 'timing.ftcplan.json', mimeType: 'application/json', buffer: Buffer.from(serializeProject(project)),
  });
  const moves = page.locator('button.step').filter({hasText: 'Straight move'});
  await moves.first().click();
  await page.getByLabel('Travel setting').selectOption('speed');
  await page.getByLabel('Move speed limit (in/s)').fill('10');
  await page.getByLabel('Wait after arrival (s)').fill('1.5');
  await moves.nth(1).click();
  await page.getByLabel('Travel setting').selectOption('duration');
  await page.getByLabel('Target travel time (s)', {exact:true}).fill('4');
  await expect(page.getByRole('slider', { name: 'Playback timeline' })).toHaveAttribute('max', '7.5');
  const saved = await download(page,'Save project');
  const updated = parseProject(saved.toString());
  expect(updated.routine.steps).toEqual([
    {type:'line', x:20, y:0, timing:{mode:'speed', speed:10}},
    {type:'wait', seconds:1.5},
    {type:'line', x:44, y:0, timing:{mode:'duration', seconds:4}},
  ]);
  const zip = unzipSync(await download(page,'Export full robot setup'));
  const expected = await exportBundle(updated);
  for (const [file, content] of Object.entries(expected)) expect(strFromU8(zip[file])).toBe(content);
  await moves.first().click();
  await page.getByLabel('Wait after arrival (s)').fill('0');
  await expect(page.getByRole('slider', {name:'Playback timeline'})).toHaveAttribute('max','6');
  await page.getByLabel('Travel setting').selectOption('global');
  const restored = parseProject((await download(page,'Save project')).toString());
  expect(restored.routine.steps[0]).toEqual(project.routine.steps[0]);
  expect(restored.routine.steps).toHaveLength(2);
});

test('Pages explains the reversal and exports a stop between the two native paths', async ({page}) => {
  const project = pedroExampleProject();
  project.routine = {start: {x: 0, y: 0, heading: 0}, steps: [
    {type: 'line', x: 12, y: 0}, {type: 'line', x: 28, y: 0}, {type: 'line', x: 18, y: 0},
  ]};
  await page.goto('./');
  await page.getByLabel('Load project file').setInputFiles({
    name: 'return.ftcplan.json', mimeType: 'application/json', buffer: Buffer.from(serializeProject(project)),
  });
  await page.locator('.problems-toggle').click();
  await expect(page.locator('.problem-message').filter({hasText: /Steps 2 → 3.*180°.*0°.*brakes and settles/}).first()).toBeVisible();
  const zip = unzipSync(await download(page, 'Export full robot setup'));
  const motion = JSON.parse(strFromU8(zip['resolved-motion.json']));
  expect(motion.motion.operations.map((step: {stopAtEnd?: string}) => step.stopAtEnd)).toEqual([undefined,'reversal',undefined]);
  const route = Object.keys(zip).find(path => path.endsWith('/PlannedPedroRoute.java'))!;
  expect(strFromU8(zip[route])).toContain('new boolean[]{true, false}');
  expect(Object.keys(zip).some(path => path.endsWith('/PlannerControlTrace.java'))).toBe(true);
});


test('Pedro downloads a self-contained program per title and reports conflicting filenames', async ({ page }, info) => {
  const [straight, cycle] = createProgramFixtures();
  const java = page.getByRole('button', {name: 'Export Pedro route (.java)', exact: true});
  const setup = page.getByRole('button', {name: 'Export full robot setup', exact: true});
  const input = page.getByLabel('Load project file');
  const title = page.getByLabel('Program title', {exact: true});
  const prefix = 'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/ftcplan/';
  const downloads: string[] = [];
  page.on('download', item => downloads.push(item.suggestedFilename()));
  await page.goto('./');
  for (const [project, className] of [[straight, 'BlueHive'], [cycle, 'Auto4PointCycle']] as const) {
    await input.setInputFiles({name: 'sample.ftcplan.json', mimeType: 'application/json', buffer: Buffer.from(serializeProject(project))});
    await expect(title).toHaveValue(project.name);
    const filename = className + '.java';
    await expect(page.getByText(filename, {exact: false}).first()).toBeVisible();
    const before = downloads.length;
    const pending = page.waitForEvent('download');
    await java.click();
    const file = await pending;
    expect(file.suggestedFilename()).toBe(filename);
    await file.saveAs(info.outputPath(filename));
    const source = await readFile(info.outputPath(filename), 'utf8');
    expect(source).toContain('package org.firstinspires.ftc.teamcode.ftcplan;');
    expect(source).toContain('class ' + className + ' extends PlannedPedroAuto');
    expect(source).toContain('name = "' + project.name + '"');
    expect(source).toContain('group = "Planner"');
    expect(source).toContain(className + '::paths');
    expect(downloads.slice(before)).toEqual([filename]);
    if (project === straight) {
      await title.fill('BlueHive');
      await expect(java).toBeDisabled();
      await expect(page.getByText(/“Blue Hive” already uses BlueHive\.java/).first()).toBeVisible();
      await page.reload();
      await expect(title).toHaveValue('BlueHive');
      await expect(java).toBeDisabled();
      await title.fill('Blue Hive');
      expect((await download(page, 'Export Pedro route (.java)')).toString()).toBe(source);
      expect(downloads.slice(before)).toEqual([filename, filename]);
    }
  }
  const pending = page.waitForEvent('download');
  await setup.click();
  const file = await pending;
  expect(file.suggestedFilename()).toMatch(/\.zip$/);
  await file.saveAs(info.outputPath('robot-setup.zip'));
  const zip = unzipSync(await readFile(info.outputPath('robot-setup.zip')));
  for (const shared of ['PedroRoutine', 'PlannedPedroAuto', 'PlannedPedroRoute', 'PlannedDevices']) {
    expect(zip[prefix + shared + '.java']).toBeDefined();
  }
});

test('an imported setup reports the missing marker binding and preserves full setup export', async ({ page }) => {
  const [installed, route] = createProgramFixtures();
  installed.robot.devices = [];
  installed.robot.actuatorGroups = [];
  const manifest = (await exportBundle(installed))['manifest.json'];
  const program = page.getByRole('button', {name:'Export Pedro route (.java)', exact:true});
  const fullSetup = page.getByRole('button', {name:'Export full robot setup', exact:true});
  const comparison = page.getByLabel('Compare routes with');
  const missingMarker = page.getByText(/Step 2 marker “collect” calls power on .*\(device-1\).*Add this target to PlannedDevices/);

  await page.goto('./');
  await page.getByLabel('Load project file').setInputFiles({
    name:'cycle.ftcplan.json', mimeType:'application/json', buffer:Buffer.from(serializeProject(route)),
  });
  await expect(program).toBeEnabled();
  await page.getByRole('button', {name:'Robot inspector', exact:true}).click();
  await page.getByLabel('Load Pedro setup manifest or ZIP').setInputFiles({
    name:'manifest.json', mimeType:'application/json', buffer:Buffer.from(manifest),
  });
  await expect(comparison).toHaveValue('imported');
  await expect(missingMarker).toBeVisible();
  await expect(program).toBeDisabled();
  await expect(fullSetup).toBeEnabled();

  await page.reload();
  await expect(page.getByLabel('Program title')).toHaveValue(route.name);
  await expect(missingMarker).toBeVisible();
  await expect(program).toBeDisabled();
  await page.getByRole('button', {name:'Review robot setup'}).click();
  await expect(comparison).toHaveValue('imported');

  const setupBytes = await download(page, 'Export full robot setup');
  const setup = unzipSync(setupBytes);
  const replacement = JSON.parse(strFromU8(setup['manifest.json']));
  expect(replacement.pedroSetup.targets.map((t: {id:string}) => t.id)).toContain('device-1');
  await expect(comparison).toHaveValue('imported');
  await expect(program).toBeDisabled();
  await comparison.selectOption({label:'Current project configuration'});
  await expect(missingMarker).toHaveCount(0);
  await expect(program).toBeEnabled();
  const java = (await download(page, 'Export Pedro route (.java)')).toString();
  expect(java).toContain('Auto4PointCycle::paths');
  expect(java).toContain('"collect"');
  await page.getByLabel('Load Pedro setup manifest or ZIP').setInputFiles({
    name:'updated-setup.zip', mimeType:'application/zip', buffer:setupBytes,
  });
  await expect(comparison).toHaveValue('imported');
  await expect(program).toBeEnabled();
});

test('an oversized compiled filename explains the limit before any download', async ({page}) => {
  const [project] = createProgramFixtures();
  project.name = 'P'.repeat(249);
  project.routine.steps.push(...Array.from({length:128}, () => ({type:'wait' as const, seconds:0.1})));
  const downloads: string[] = [];
  page.on('download', file => downloads.push(file.suggestedFilename()));
  await page.goto('./');
  await page.getByLabel('Load project file').setInputFiles({
    name:'long-title.ftcplan.json', mimeType:'application/json', buffer:Buffer.from(serializeProject(project)),
  });
  await page.getByRole('button', {name:'Export Pedro route (.java)', exact:true}).click();
  await expect(page.getByRole('alert')).toContainText('$PlannerRouteData0.class');
  expect(downloads).toEqual([]);
  await page.getByLabel('Program title', {exact:true}).fill('FitsAfterRenaming');
  expect((await download(page, 'Export Pedro route (.java)')).toString()).toContain('class FitsAfterRenaming extends PlannedPedroAuto');
});

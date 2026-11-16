import { existsSync } from 'node:fs';
import { defineConfig, devices } from '@playwright/test';

const chrome = '/Applications/Google Chrome.app/Contents/MacOS/Google Chrome';
export default defineConfig({
  testDir: './tests', testMatch: 'pages.spec.ts', timeout: 60_000,
  expect: { timeout: 15_000 }, workers: 1,
  outputDir: 'test-results/pages',
  use: {
    ...devices['Desktop Chrome'], viewport: { width: 1440, height: 1000 },
    baseURL: process.env.FTC_PAGES_URL ?? 'http://127.0.0.1:4173/ftc-autonomous-planner/',
    trace: 'retain-on-failure',
    launchOptions: { executablePath: process.env.FTC_PLAN_CHROME ?? (process.platform === 'darwin' && existsSync(chrome) ? chrome : undefined) },
  },
  webServer: process.env.FTC_PAGES_URL ? undefined : {
    command: 'npm run preview:pages', url: 'http://127.0.0.1:4173/ftc-autonomous-planner/',
    timeout: 30_000, reuseExistingServer: !process.env.CI,
  },
});

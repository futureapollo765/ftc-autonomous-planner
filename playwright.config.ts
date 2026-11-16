import { existsSync } from 'node:fs';
import { defineConfig, devices } from '@playwright/test';

const macChrome = '/Applications/Google Chrome.app/Contents/MacOS/Google Chrome';
const executablePath = process.env.FTC_PLAN_CHROME
  ?? (process.platform === 'darwin' && existsSync(macChrome) ? macChrome : undefined);

export default defineConfig({
  testDir: './tests',
  testMatch: '*.spec.ts',
  testIgnore: 'pages.spec.ts',
  timeout: 60_000,
  expect: { timeout: 20_000 },
  workers: 1,
  use: {
    ...devices['Desktop Chrome'],
    viewport: { width: 1440, height: 1000 },
    baseURL: 'http://127.0.0.1:5173',
    actionTimeout: 12_000,
    trace: 'retain-on-failure',
    launchOptions: { executablePath },
  },
  webServer: {
    command: 'npm run dev',
    url: 'http://127.0.0.1:5173',
    timeout: 30_000,
    reuseExistingServer: !process.env.CI,
  },
});

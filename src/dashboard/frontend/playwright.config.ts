import { defineConfig } from '@playwright/test'

export default defineConfig({
  testDir: './tests',
  timeout: 45000,
  use: {
    baseURL: process.env.GAZEBO_ACCEPTANCE
      ? process.env.DASHBOARD_URL || 'http://127.0.0.1:5173'
      : 'http://127.0.0.1:4179',
    viewport: { width: 1440, height: 900 },
  },
  webServer: process.env.GAZEBO_ACCEPTANCE ? undefined : {
    command: 'npm run dev -- --host 127.0.0.1 --port 4179 --strictPort',
    url: 'http://127.0.0.1:4179',
    reuseExistingServer: !process.env.CI,
  },
})

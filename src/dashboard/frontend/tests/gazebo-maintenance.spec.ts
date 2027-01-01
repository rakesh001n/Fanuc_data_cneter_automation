import { test, expect, type Page } from '@playwright/test'

test.skip(!process.env.GAZEBO_ACCEPTANCE,
  'Set GAZEBO_ACCEPTANCE=1 after starting a fresh isolated Gazebo, rosbridge, bridge, and frontend.')

const targets = [
  { server: '2', drive: '1', bay: 17 },
  { server: '4', drive: '5', bay: 1 },
]

async function status(page: Page) {
  return page.evaluate(async () => {
    const response = await fetch('/monitor-api/status', { cache: 'no-store' })
    return response.json()
  })
}

async function waitForEvent(page: Page, bay: number, value: string, source: string) {
  await expect.poll(async () => {
    const snapshot = await status(page)
    return snapshot.telemetry?.bayId === bay && (snapshot.telemetry?.events ?? []).some(
      (event: { source?: string; value?: string }) =>
        source === event.source && event.value === value,
    )
  }, { timeout: 600_000 }).toBe(true)
}

async function assertPerceptionJoints(page: Page) {
  const pose = {
    crx_J1: -0.0174533,
    crx_J2: 0.645772,
    crx_J3: -1.71042,
    crx_J4: 3.08923,
    crx_J5: -2.18166,
    crx_J6: -3.1765,
  }
  await expect.poll(async () => page.evaluate(async (expected) => {
    const response = await fetch('/monitor-api/robot', { cache: 'no-store' })
    const snapshot = await response.json()
    const positions = snapshot.telemetry?.streams?.joints?.value as Record<string, number> | undefined
    return !!positions && Object.entries(expected).every(([joint, target]) =>
      Number.isFinite(positions[joint]) && Math.abs(positions[joint] - target) <= 0.02)
  }, pose), { timeout: 30_000 }).toBe(true)
}

// Run each case against a fresh isolated world. Never acknowledge a cleared
// AMR deck on behalf of the operator after a previous placement.
for (const target of targets) {
  test(`real maintenance removal through placement: bay ${target.bay}`, async ({ page }) => {
    test.setTimeout(1_200_000)
    await page.goto('/demo/maintenance')
    await expect(page.getByRole('button', { name: 'Start Removal' })).toBeEnabled({ timeout: 90_000 })
    await expect(page.getByText('ROS job ID', { exact: true }).locator('..')).toContainText('—')
    await page.getByRole('combobox', { name: 'server', exact: true }).selectOption(target.server)
    await page.getByLabel('HDD bay').selectOption(target.drive)
    await expect(page.getByText(`HDD marker / bay ID`, { exact: true }).locator('..'))
      .toContainText(String(target.bay))
    await page.getByRole('button', { name: 'Start Removal' }).click()
    await expect(page.getByText('AWAITING APPROVAL', { exact: true }))
      .toBeVisible({ timeout: 300_000 })
    await assertPerceptionJoints(page)
    await page.getByRole('button', { name: 'Approve removal' }).click()

    for (const stage of ['EJECTED', 'GRASPED', 'PLACED'])
      await waitForEvent(page, target.bay, stage, 'bay')
    await waitForEvent(page, target.bay, 'COMPLETE', 'task')
  })
}

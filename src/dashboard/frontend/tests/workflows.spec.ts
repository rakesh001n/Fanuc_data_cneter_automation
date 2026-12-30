import { test, expect, type Page } from '@playwright/test'
import { savedArmPoses } from '../src/services/moveitRosbridgeService'

async function measuredPose(page: Page, positions = savedArmPoses.perception_pose) {
  await page.route('**/monitor-api/robot', route => route.fulfill({json: {
    state: 'live', telemetry: {streams: {joints: {state: 'live', value: positions}}},
  }}))
}

test('inspection requests perception pose and stops if MoveIt rejects the move', async ({page}) => {
  await measuredPose(page, savedArmPoses.Home)
  const commands: string[] = []
  await page.routeWebSocket('ws://127.0.0.1:9090/', socket => {
    socket.onMessage(raw => {
      const packet = JSON.parse(raw.toString())
      if (packet.op !== 'publish' || packet.topic !== '/dashboard/move_arm/command') return
      const command = JSON.parse(packet.msg.data)
      commands.push(command.target_name)
      socket.send(JSON.stringify({op: 'publish', topic: '/dashboard/move_arm/status',
        msg: {data: JSON.stringify({request_id: command.request_id, state: 'failed', message: 'Path rejected'})}}))
    })
  })
  await page.goto('/demo/inspection')
  await page.getByRole('button', {name: 'Start Inspection'}).click()
  await expect(page.getByRole('alert')).toHaveText('Pose check: Path rejected')
  expect(commands).toEqual(['perception_pose'])
})

async function visit(page: Page, name: string) {
  await page
    .getByRole('navigation')
    .getByRole('link', { name, exact: true })
    .click()
}
async function fast(page: Page) {
  await page.goto('/demo')
  await visit(page, 'Settings')
  await page.getByLabel('Simulation speed').selectOption('4')
}
async function command(page: Page, text: string) {
  await page.getByRole('textbox', { name: 'Operator command' }).fill(text)
  await page.getByRole('button', { name: 'Send', exact: true }).click()
}

test('inspect, inject memory fault, inspect again, export evidence and review history', async ({
  page,
}) => {
  await fast(page)
  await command(page, 'Check the lights on rack 3 server 2')
  await expect(
    page.getByRole('button', { name: 'Export JSON', exact: true }),
  ).toBeVisible({ timeout: 10000 })
  await visit(page, 'Fault Simulation')
  const memoryLight = page.getByRole('img', {
    name: 'Memory light on server 2',
  })
  await expect(memoryLight).toHaveCSS('background-color', 'rgb(34, 197, 94)')
  await page.getByRole('button', { name: 'Inject Fault', exact: true }).click()
  await expect(memoryLight).toHaveCSS('background-color', 'rgb(239, 68, 68)')
  await expect(
    page.getByText('Awaiting inspection', { exact: true }),
  ).toBeVisible()
  await page.getByRole('button', { name: 'Run Vision Inspection' }).click()
  await visit(page, 'Server Inspection')
  await expect(page.getByText('Fault detected', { exact: true })).toBeVisible({
    timeout: 10000,
  })
  const dl = page.waitForEvent('download')
  await page.getByRole('button', { name: 'Export JSON', exact: true }).click()
  expect((await dl).suggestedFilename()).toMatch(/INS-.+\.json/)
  await visit(page, 'Task History')
  await page.getByRole('button', { name: 'Details' }).first().click()
  await expect(page.getByRole('dialog')).toContainText('Memory')
})
test('STOP requires confirmation and a refresh never starts or resumes a job', async ({
  page,
}) => {
  await measuredPose(page)
  await page.goto('/demo')
  await command(page, 'Inspect rack 3 server 2')
  await page.getByRole('button', { name: 'STOP', exact: true }).click()
  await expect(page.getByRole('dialog')).toContainText(
    'not a hardware emergency stop',
  )
  await page
    .getByRole('button', { name: 'Stop mock task', exact: true })
    .click()
  await expect(
    page.getByRole('button', { name: 'Start Inspection' }),
  ).toBeEnabled()
  await page.getByRole('button', { name: 'Start Inspection' }).click()
  await page.reload()
  await expect(
    page.getByRole('button', { name: 'Start Inspection' }),
  ).toBeEnabled()
  await visit(page, 'Task History')
  await page.getByRole('button', { name: 'Details' }).first().click()
  await expect(page.getByRole('dialog')).toContainText(
    'Browser session interrupted',
  )
})
test('injected state stays separate from a simulated false negative', async ({
  page,
}) => {
  await fast(page)
  await command(page, 'Set memory fault on rack 3 server 2')
  await page.getByLabel('Vision scenario').selectOption('False negative')
  await page.getByRole('button', { name: 'Run Vision Inspection' }).click()
  await expect(
    page.getByRole('row').filter({ hasText: 'Mismatch' }),
  ).toContainText('Memory', { timeout: 10000 })
})
test('approved removal releases to deck, then completes after retreat and persists', async ({
  page,
}) => {
  await fast(page)
  await command(page, 'Remove drive 1 from rack 3 server 2')
  await expect(page.getByRole('dialog')).toContainText('slot_01_bay_1')
  await page.getByRole('button', { name: 'Approve removal' }).click()
  await expect(
    page.getByText('Occupied · drive 1', { exact: true }),
  ).toBeVisible({ timeout: 10000 })
  await expect(page.getByText('Ready for a job', { exact: true })).toBeVisible({
    timeout: 5000,
  })
  await page.reload()
  await expect(
    page.getByRole('button', { name: 'Start Removal' }),
  ).toBeDisabled()
  await visit(page, 'Task History')
  const row = page.getByRole('row').filter({ hasText: 'HDD removal' }).first()
  await expect(row).toContainText('Completed')
  await row.getByRole('button', { name: 'Details' }).click()
  await expect(page.getByRole('dialog')).toContainText('Robot retreat')
})
test('cancel before motion, then cancel while holding and retain recovery after reload', async ({
  page,
}) => {
  await fast(page)
  await visit(page, 'HDD Maintenance')
  await page.getByRole('button', { name: 'Start Removal' }).click()
  await page.getByRole('button', { name: 'Decline' }).click()
  await page.getByRole('button', { name: 'Start Removal' }).click()
  await page.getByRole('button', { name: 'Approve removal' }).click()
  await expect(page.getByText('GRASPED', { exact: true }).first()).toBeVisible({
    timeout: 10000,
  })
  await page.getByRole('button', { name: 'Cancel task', exact: true }).click()
  await expect(page.getByText(/Drive held\. Automatic reset/)).toBeVisible()
  await page.reload()
  await expect(
    page.getByRole('button', { name: 'Start Removal' }),
  ).toBeDisabled()
  await visit(page, 'Task History')
  await expect(
    page.getByRole('row').filter({ hasText: 'HDD removal' }).first(),
  ).toContainText('Recovery Required')
})
test('ambiguous commands, unavailable bays, inconclusive inspections and duplicate motion', async ({
  page,
}) => {
  await measuredPose(page)
  await fast(page)
  await command(page, 'Remove the faulty drive.')
  await expect(page.locator('.console-extra')).toContainText(
    'Please specify the rack, server and drive number',
  )
  await visit(page, 'HDD Maintenance')
  await page.getByLabel('HDD bay').selectOption('2')
  await expect(
    page.getByRole('button', { name: 'Start Removal' }),
  ).toBeDisabled()
  await visit(page, 'Server Inspection')
  await page.getByLabel('Vision scenario').selectOption('Missing marker')
  await page.getByRole('button', { name: 'Start Inspection' }).click()
  await expect(
    page.getByRole('button', { name: 'Start Inspection' }),
  ).toBeDisabled()
  await expect(
    page.locator('.kv').getByText('Inconclusive', { exact: true }),
  ).toBeVisible()
})
test('navigation, image capture, theme, narrow viewport and no external requests', async ({
  page,
}) => {
  const errors: string[] = [],
    external: string[] = []
  page.on('pageerror', (e) => errors.push(e.message))
  page.on('websocket', (socket) => external.push(socket.url()))
  await page.route('**/monitor-api/status', route => route.fulfill({json: {
    state: 'live', capture: '123.456', jpeg: '/9j/2Q==', servers: [],
  }}))
  page.on('request', (r) => {
    if (
      /^https?:/.test(r.url()) &&
      new URL(r.url()).origin !== 'http://127.0.0.1:4179'
    )
      external.push(r.url())
  })
  await page.goto('/demo')
  for (const name of [
    'Server Inspection',
    'HDD Maintenance',
    'Fault Simulation',
    'Robot Monitoring',
    'Vision System',
  ])
    await visit(page, name)
  const dl = page.waitForEvent('download')
  await page.getByRole('button', { name: 'Save annotated image' }).click()
  expect((await dl).suggestedFilename()).toMatch(/-status-123\.456\.jpg$/)
  await visit(page, 'Task History')
  await visit(page, 'Settings')
  await page.getByLabel('Appearance').selectOption('Light')
  await expect(page.locator('html')).toHaveAttribute('data-theme', 'light')
  await page.setViewportSize({ width: 390, height: 844 })
  await page.getByRole('button', { name: 'Open navigation' }).click()
  await visit(page, 'Dashboard')
  expect(
    await page.evaluate(() => document.documentElement.scrollWidth),
  ).toBeLessThanOrEqual(390)
  expect(errors).toEqual([])
  expect(external).toEqual([])
})

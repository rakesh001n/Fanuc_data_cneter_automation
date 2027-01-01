import { test, expect, type Page } from '@playwright/test'
import { savedArmPoses } from '../src/services/moveitRosbridgeService'

async function measuredPose(page: Page, positions = savedArmPoses.perception_pose) {
  await page.route('**/monitor-api/robot', route => route.fulfill({json: {
    state: 'live', telemetry: {streams: {joints: {state: 'live', value: positions}}},
  }}))
}

// Fixture tests must not discover or command a dashboard running on the host.
test.beforeEach(async ({ page }) => {
  await page.routeWebSocket('ws://127.0.0.1:9090/', socket => socket.close())
  await measuredPose(page)
})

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
test('demo maintenance fails closed without rosbridge and never creates a mock task', async ({
  page,
}) => {
  await page.goto('/demo/maintenance')
  const start = page.getByRole('button', { name: 'Start Removal' })
  await expect(start).toBeDisabled()
  await expect(page.getByText(/rosbridge|coordinator/i).first()).toBeVisible({
    timeout: 10000,
  })
  await expect(page.getByText('ROS job ID', { exact: true })).toBeVisible()
  await expect(page.getByText('ROS stage', { exact: true })).toBeVisible()
})

test('demo maintenance uses ROS selection, evidence, approval and stages only', async ({ page }) => {
  const commands: Array<{ service: string; args: unknown }> = []
  let status = {
    selectable_bays: true, can_select: true, target_visible: true,
    instance_id: 'test-world', placed_bays: [1],
    bay_id: 17, job_id: '', state: 'IDLE', stage: 'IDLE',
    message: 'Waiting for a removal request', bay_ready: true, can_prepare: true,
  }
  await page.route('**/monitor-api/robot', route => route.fulfill({ json: {
    state: 'live',
    telemetry: { streams: { joints: { state: 'live', value: savedArmPoses.perception_pose } } },
  } }))
  await page.route('**/monitor-api/status', route => route.fulfill({ json: {
    state: 'live',
    telemetry: {
      bayId: 17,
      streams: {
        marker: { state: 'live', value: 17 },
        rgb: { state: 'live', value: 'rgb' },
        depth: { state: 'live', value: 'depth' },
      },
      events: [],
    },
  } }))
  await page.routeWebSocket('ws://127.0.0.1:9090/', socket => {
    socket.onMessage(raw => {
      const { op, service, args, id } = JSON.parse(String(raw))
      if (op !== 'call_service') return
      const send = (values: object, result = true) => socket.send(JSON.stringify({
        op: 'service_response', service, id, result, values,
      }))
      if (service === '/dashboard/hdd/get_status') {
        send({ success: true, message: JSON.stringify(status) })
        return
      }
      commands.push({ service, args })
      if (service === '/dashboard/hdd/select') {
        status = { ...status, bay_id: (args as { bay_id: number }).bay_id }
      } else if (service === '/dashboard/hdd/prepare') {
        status = { ...status, job_id: 'ros-job', state: 'AWAITING_APPROVAL',
          stage: 'AWAITING_APPROVAL', can_prepare: false }
      } else if (service === '/dashboard/hdd/approve') {
        status = { ...status, state: 'RUNNING', stage: 'PREPRESS',
          message: 'Approval accepted' }
      }
      send({ success: true, message: status.message, job_id: status.job_id })
    })
  })
  await page.goto('/demo/maintenance')
  await expect(page.getByRole('button', { name: 'Start Removal' })).toBeEnabled()
  await expect(page.getByTitle('Server 4 · Drive 5 · marker 1 · empty')).toBeVisible()
  await page.getByRole('button', { name: 'Reset dashboard session' }).click()
  await expect(page.getByTitle('Server 4 · Drive 5 · marker 1 · empty')).toBeVisible()
  await page.getByRole('button', { name: 'Start Removal' }).click()
  await expect(page.getByText('AWAITING APPROVAL', { exact: true })).toBeVisible({
    timeout: 10000,
  })
  await page.getByLabel('HDD bay').selectOption('2')
  await expect(page.getByRole('button', { name: 'Approve removal' })).toBeDisabled()
  await page.getByLabel('HDD bay').selectOption('1')
  await page.getByRole('button', { name: 'Approve removal' }).click()
  await expect(page.getByText('PREPRESS', { exact: true }).first()).toBeVisible()
  expect(commands).toEqual([
    { service: '/dashboard/hdd/select', args: { bay_id: 17, job_id: '' } },
    { service: '/dashboard/hdd/prepare', args: { bay_id: 17, job_id: '' } },
    { service: '/dashboard/hdd/approve', args: { bay_id: 17, job_id: 'ros-job' } },
  ])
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

test('overview shows ROS camera frames and withholds the image when the feed is stale', async ({ page }) => {
  const jpeg = await page.evaluate(() => document.createElement('canvas').toDataURL('image/jpeg').split(',')[1])
  let stale = false
  let capture = '123.456'
  await page.route('**/monitor-api/status', route => route.fulfill({ json: {
    state: 'waiting', telemetry: { streams: {
      rgb: { state: stale ? 'stale' : 'live', capture, value: stale ? null : jpeg },
    }, events: [] },
  } }))
  await page.goto('/demo')
  const image = page.getByRole('img', { name: 'ROS camera /bay/image_raw' })
  await expect.poll(() => image.evaluate((element: HTMLImageElement) => element.naturalWidth)).toBe(300)
  await page.getByRole('button', { name: 'Pause feed' }).click()
  capture = '124.000'
  await expect(page.getByText(/\/bay\/image_raw · ROS 123\.456 s/)).toBeVisible()
  await page.getByRole('button', { name: 'Resume feed' }).click()
  await expect(page.getByText(/\/bay\/image_raw · ROS 124\.000 s/)).toBeVisible()
  const download = page.waitForEvent('download')
  await page.getByRole('button', { name: 'Capture image' }).click()
  expect((await download).suggestedFilename()).toMatch(/-rgb-124\.000\.jpg$/)

  stale = true
  await expect(page.getByText('STALE · No current image.')).toBeVisible()
  await expect(image).toHaveCount(0)
  await expect(page.getByRole('button', { name: 'Capture image' })).toBeDisabled()
})

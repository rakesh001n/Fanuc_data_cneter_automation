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

test('inspection uses the ROS coordinator and displays its live detector report', async ({page}) => {
  const report = {
    server_id: 'rack_3_server_2', aruco_id: 209, capture: '12.300000000',
    frame: 'wrist_camera_optical', width: 640, height: 480,
    detections: [
      {component: 'Memory', class_id: 4, color: 'RED', confidence: null,
        bbox: [10, 10, 20, 20]},
    ],
  }
  let state: Record<string, unknown> = {
    bay_id: 1, job_id: '', state: 'IDLE', stage: 'IDLE',
    message: 'Waiting', bay_ready: true, can_prepare: true,
    can_inspect: true, inspection_target: 'rack_3_server_2',
    inspection_message: 'Ready for inspection',
    inspection: {id: '', state: 'IDLE', report: null},
  }
  await page.route('**/monitor-api/status', route => route.fulfill({json: {
    state: 'live', capture: '12.300000000', width: 640, height: 480,
    matchedRgb: '/9j/2Q==',
    servers: [{id: 'rack_3_server_2', marker: 209, regions: [
      {component: 'Memory', color: 'RED', confidence: null, bbox: [10, 10, 20, 20]},
    ]}],
  }}))
  await page.routeWebSocket('ws://127.0.0.1:9090/', socket => {
    socket.onMessage(raw => {
      const packet = JSON.parse(String(raw))
      if (packet.op !== 'call_service') return
      if (packet.service === '/dashboard/hdd/get_status') {
        socket.send(JSON.stringify({op: 'service_response', service: packet.service,
          id: packet.id, result: true, values: {success: true, message: JSON.stringify(state)}}))
      } else if (packet.service === '/dashboard/inspection/start') {
        state = {...state, inspection_message: 'Marker 209 observed · Memory: RED',
          inspection: {id: 'ros-inspection', state: 'COMPLETE', report}}
        socket.send(JSON.stringify({op: 'service_response', service: packet.service,
          id: packet.id, result: true, values: {success: true, message: 'Inspection started'}}))
      }
    })
  })
  await page.goto('/demo/inspection')
  await page.getByRole('button', {name: 'Start Inspection'}).click()
  await expect(page.getByText('Fault detected', {exact: true})).toBeVisible()
  await expect(page.getByText('Memory', {exact: true}).last()).toBeVisible()
  await expect(page.getByText('ROS inspection ID', {exact: true})).toBeVisible()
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

test('fault simulation labels its browser scenario separately from ROS inspection', async ({page}) => {
  await page.goto('/demo/faults')
  await expect(page.getByText(/camera-based results after applying a fault/i)).toBeVisible()
  await expect(page.getByRole('button', {name: 'Run mock inspection'})).toBeVisible()
})
test('inspection does not create a browser-local job on reload', async ({page}) => {
  await page.goto('/demo/inspection')
  await expect(page.getByText('ROS inspection report', {exact: true})).toBeVisible()
  await page.reload()
  await expect(page.getByText('No completed ROS inspection report.', {exact: false})).toBeVisible()
})
test('inspection has no browser scenario selector', async ({page}) => {
  await page.goto('/demo/inspection')
  await expect(page.getByLabel('Vision scenario')).toHaveCount(0)
  await expect(page.getByRole('button', {name: 'Start Inspection'})).toBeVisible()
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
  await expect(page.getByLabel('Vision scenario')).toHaveCount(0)
  await expect(page.getByText(/ROS inspection target/i).first()).toBeVisible()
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

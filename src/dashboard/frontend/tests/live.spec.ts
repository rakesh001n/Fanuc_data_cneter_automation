import { expect, test } from '@playwright/test'

test('MoveIt presets and sliders preview locally; only Send to Gazebo publishes a command', async ({page}) => {
  const sockets: string[] = []
  const commands: Array<Record<string, unknown>> = []
  page.on('websocket', socket => sockets.push(socket.url()))
  await page.routeWebSocket('ws://127.0.0.1:9090/', socket => {
    socket.onMessage(raw => {
      if (typeof raw !== 'string') return
      let message: {op?: string; topic?: string; msg?: {data?: string}}
      try {
        message = JSON.parse(raw)
      } catch {
        return
      }
      if (message.op !== 'publish' || message.topic !== '/dashboard/move_arm/command' || !message.msg?.data) return
      const command = JSON.parse(message.msg.data) as Record<string, unknown>
      commands.push(command)
      socket.send(JSON.stringify({
        op: 'publish',
        topic: '/dashboard/move_arm/status',
        msg: {data: JSON.stringify({
          request_id: command.request_id,
          state: 'succeeded',
          message: 'Mock MoveIt goal complete',
        })},
      }))
    })
  })
  await page.route('**/monitor-api/status', route =>
    route.fulfill({json: {state: 'waiting', telemetry: {streams: {}, events: []}}}),
  )
  await page.route('**/monitor-api/robot', route =>
    route.fulfill({json: {state: 'waiting', telemetry: {streams: {}, history: []}}}),
  )
  await page.goto('/demo/settings')
  await page.getByLabel('Simulation speed').selectOption('4')
  await page.getByRole('link', {name: 'Robot Monitoring'}).click()
  await page.getByRole('button', {name: 'Home pose'}).click()
  await expect(page.getByText(
    'Home selected for local preview. Click Send to Gazebo to move.',
  )).toBeVisible()
  await page.getByLabel('crx_J1 target').press('ArrowRight')
  await expect(page.getByText(
    'Slider target preview only; no ROS command sent.',
  )).toBeVisible()
  await expect(page.getByRole('button', {name: 'Send to Gazebo'})).toBeEnabled()
  expect(sockets).toEqual([])
  await page.getByRole('button', {name: 'Send to Gazebo'}).click()
  await expect(page.getByText('succeeded: Mock MoveIt goal complete')).toBeVisible()
  expect(commands).toHaveLength(1)
  expect(commands[0].target_name).toBe('joint_target')
  expect(commands[0].speed_multiplier).toBe(4)
  expect(commands[0].joint_names).toEqual([
    'crx_J1', 'crx_J2', 'crx_J3', 'crx_J4', 'crx_J5', 'crx_J6',
  ])
})

test('live monitoring isolates target evidence and retires stale readings', async ({page}) => {
  let state = 'live'
  await page.route('**/monitor-api/status', route => {
    expect(route.request().method()).toBe('GET')
    return route.fulfill({json: {
      state, capture: '123.456000000', frame: 'wrist_camera_optical', age: 0.2,
      servers: [{id: 'rack_3_server_2', marker: 209, readings: {Power:['RED',0.96]}}],
      telemetry: {streams: {depth: {state: 'live', capture: '125.0', value: 'AQID'}}, events: []},
    }})
  })
  await page.goto('/')
  await expect(page.getByText('DETECTED 209')).toBeVisible()
  await expect(page.getByText('Red · Fault')).toBeVisible()
  await expect(page.getByText('Not observed', {exact:true}).first()).toBeVisible()
  const feed = page.getByLabel('Vision feed')
  await expect(feed).toHaveValue('rgb')
  await feed.selectOption('status')
  await expect(page.getByText('WAITING FOR IMAGE · No current image.')).toBeVisible()
  await expect(page.getByRole('button',{name:'STOP'})).toHaveCount(0)
  const observedTarget = page.getByLabel('Observed target')
  await expect(observedTarget.locator('option')).toHaveCount(4)
  await observedTarget.selectOption('rack_3_server_3')
  await expect(page.getByText('Expected ArUco 210')).toBeVisible()
  await expect(page.getByText('NO CURRENT TARGET')).toBeVisible()
  await expect(page.getByText('No current readings for rack_3_server_3.')).toBeVisible()
  await observedTarget.selectOption('rack_3_server_2')
  state = 'stale'
  await expect(page.getByText('STALE',{exact:true})).toBeVisible()
  await expect(page.getByText('Red · Fault')).toHaveCount(0)
  await feed.selectOption('depth')
  await expect(page.getByRole('img', {name:'ROS camera /bay/depth/image_raw'})).toHaveAttribute('src', 'data:image/jpeg;base64,AQID')
  await expect(page.getByText('/bay/depth/image_raw · ROS 125.0 s')).toBeVisible()
  await feed.selectOption('camera')
  await expect(page.getByRole('img', {name:'ROS camera /bay/depth/image_raw'})).toHaveCount(0)
})

test('HDD and robot feedback remain independent of inspection and target lookup', async ({page}) => {
  let stale = false
  let connected = true
  await page.route('**/monitor-api/status', route => {
    expect(route.request().method()).toBe('GET')
    if (!connected) return route.abort()
    const live = (value: unknown) => ({state: 'live', age: 0.2, value})
    return route.fulfill({json: {
      state: 'waiting', telemetry: {bayId: 1, streams: {
        force: stale ? {state: 'stale', age: 6, value: null} : live(0.42),
        marker: live(17), grasp: live('PLACED'), joints: live({joint_1: 1.2}),
      }, events: [{source: 'grasp', value: 'PLACED', received: 1798608800}]},
    }})
  })
  await page.goto('/live')
  await expect(page.getByText('0.42 N', {exact:false})).toBeVisible()
  await expect(page.getByText('1.2000')).toBeVisible()
  await page.getByLabel('Drive to look up').selectOption('2')
  await expect(page.getByText(/expected HDD marker/)).toContainText('16')
  await expect(page.locator('dl div').filter({hasText:'Observed HDD marker'})).toContainText('17')
  stale = true
  await expect(page.locator('dl div').filter({hasText:'Button force'})).toContainText('STALE')
  await expect(page.getByText('0.42 N', {exact:false})).toHaveCount(0)
  await expect(page.getByText('1.2000')).toBeVisible()
  connected = false
  await expect(page.getByText('No current joint feedback.')).toBeVisible()
  await expect(page.locator('dl div').filter({hasText:'Grasp stage'})).toContainText('Disconnected')
})

test('live monitor keeps sidebar and robot monitoring renders real ROS samples', async ({page}) => {
  const modelErrors: string[] = []
  page.on('console', message => {
    if (message.type() === 'error') modelErrors.push(`console: ${message.text()}`)
  })
  page.on('pageerror', error => modelErrors.push(`page: ${error.message}`))
  page.on('requestfailed', request => {
    if (request.url().includes('/robot/')) {
      modelErrors.push(`${request.url()} :: ${request.failure()?.errorText}`)
    }
  })
  page.on('response', response => {
    if (response.url().includes('/robot/') && !response.ok()) {
      modelErrors.push(`${response.status()} ${response.url()}`)
    }
  })
  await page.route('**/monitor-api/status', route => route.fulfill({json:{state:'waiting',telemetry:{bayId:1,streams:{},events:[]}}}))
  await page.route('**/monitor-api/robot', route => route.fulfill({json:{
    state:'live',telemetry:{bayId:1,streams:{
      joints:{state:'live',age:0.1,capture:'10.2',value:{crx_J1:0,crx_J2:0.2,crx_J3:0.4,crx_J4:0.6,crx_J5:0.8,crx_J6:1}},
      velocities:{state:'live',age:0.1,capture:'10.2',value:{crx_J1:0.1}},
      tcp:{state:'live',age:0.1,capture:'10.2',value:[500,120,300,0,90,20]},
    },history:[{t:10,crx_J1:0,crx_J2:11,crx_J3:22,crx_J4:33,crx_J5:44,crx_J6:55},{t:11,crx_J1:20,crx_J2:21,crx_J3:32,crx_J4:43,crx_J5:54,crx_J6:65}]},
  }}))
  await page.goto('/')
  await expect(page.getByRole('navigation').getByRole('link',{name:'Live monitor'})).toHaveClass(/active/)
  await expect(page.getByRole('button',{name:'STOP'})).toHaveCount(0)
  await page.getByRole('navigation').getByRole('link',{name:'Robot Monitoring'}).click()
  await expect(page.getByText('Joints · LIVE',{exact:false})).toBeVisible()
  const loadedModel = page.getByText(/CRX-10iA\/L \+ static Rack 3/)
  await expect(
    loadedModel.or(page.getByText(/Model asset failed:/)),
    modelErrors.join('\n') || 'The arm and rack visual models should load.',
  ).toBeVisible({timeout: 30_000})
  if (!(await loadedModel.isVisible())) {
    throw new Error(await page.getByText(/Model asset failed:/).innerText())
  }
  await expect(page.getByText('57.30°')).toBeVisible()
  await expect(page.getByText('500.00 mm')).toBeVisible()
  await expect(page.getByText(/ROS time \(s\)/)).toBeVisible()
})

test('live HDD approval and cancellation use the configured bay and never replay on reload', async ({page}) => {
  const commands: Array<{ service: string; args: unknown }> = []
  let available = true
  let status = {
    bay_id: 1, job_id: '', state: 'IDLE', stage: 'IDLE',
    message: 'Waiting for a removal request', bay_ready: true, can_prepare: true,
  }
  await page.route('**/monitor-api/status', route =>
    route.fulfill({json: {state: 'waiting', telemetry: {streams: {}, events: []}}}),
  )
  await page.routeWebSocket('ws://127.0.0.1:9090/', socket => {
    socket.onMessage(raw => {
      const { op, service, args, id } = JSON.parse(String(raw))
      if (op !== 'call_service') return
      const send = (values: object, result = true) => socket.send(JSON.stringify({
        op: 'service_response', service, id, result, values,
      }))
      if (service === '/dashboard/hdd/get_status') {
        if (available) send({ success: true, message: JSON.stringify(status) })
        else send({ message: 'Coordinator unavailable' }, false)
        return
      }
      commands.push({ service, args })
      if (service === '/dashboard/hdd/prepare') {
        status = { ...status, job_id: 'live-test-job', state: 'AWAITING_APPROVAL', can_prepare: false }
      } else if (service === '/dashboard/hdd/approve') {
        status = { ...status, state: 'RUNNING', stage: 'PREPRESS' }
        // The approval reached ROS, but the browser didn't get its reply.
        void socket.close()
        return
      } else if (service === '/dashboard/hdd/cancel') {
        status = { ...status, state: 'CANCELLING', message: 'Waiting for the job to stop' }
      }
      send({ success: true, message: status.message, job_id: status.job_id })
    })
  })
  await page.goto('/live')
  const prepare = page.getByRole('button', { name: 'Prepare', exact: true })
  const approve = page.getByRole('button', { name: 'Approve removal' })
  const cancel = page.getByRole('button', { name: 'Cancel removal' })
  await expect(page.getByText('Rack 3 / Server 4 / Drive 5', { exact: true })).toBeVisible()
  await expect(approve).toBeDisabled()
  expect(commands).toEqual([])

  await prepare.click()
  await expect(approve).toBeEnabled()
  await page.reload()
  await expect(approve).toBeEnabled()
  expect(commands).toEqual([{ service: '/dashboard/hdd/prepare', args: { bay_id: 1, job_id: '' } }])

  await approve.click()
  await expect(page.getByRole('alert')).toContainText('Rosbridge disconnected')
  await expect(cancel).toBeEnabled()
  await expect(approve).toBeDisabled()
  await cancel.click()
  await expect(page.getByText('Waiting for the job to stop')).toBeVisible()
  await expect(cancel).toBeDisabled()
  expect(commands.slice(1)).toEqual([
    { service: '/dashboard/hdd/approve', args: { bay_id: 1, job_id: 'live-test-job' } },
    { service: '/dashboard/hdd/cancel', args: { bay_id: 1, job_id: 'live-test-job' } },
  ])

  available = false
  await expect(page.getByText('NO STATUS')).toBeVisible()
  await expect(prepare).toBeDisabled()
  await expect(approve).toBeDisabled()
  await expect(cancel).toBeDisabled()
  expect(commands).toHaveLength(3)
})

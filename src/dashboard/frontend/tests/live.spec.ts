import { expect, test } from '@playwright/test'

test('live monitoring isolates target evidence and retires stale readings', async ({page}) => {
  let state = 'live'
  await page.route('**/monitor-api/status', route => {
    expect(route.request().method()).toBe('GET')
    return route.fulfill({json: {
      state, capture: '123.456000000', frame: 'wrist_camera_optical', age: 0.2,
      servers: [{id: 'rack_3_server_2', marker: 209, readings: {Power:['RED',0.96]}}],
    }})
  })
  await page.goto('/')
  await page.getByRole('link', {name:'Live monitor'}).click()
  await expect(page.getByText('DETECTED 209')).toBeVisible()
  await expect(page.getByText('Red · Fault')).toBeVisible()
  await expect(page.getByText('Not observed', {exact:true}).first()).toBeVisible()
  await expect(page.getByText('No fresh capture-matched image.')).toBeVisible()
  await expect(page.getByRole('button',{name:'STOP'})).toHaveCount(0)
  await page.getByLabel('Observed target').selectOption('rack_2_server_1')
  await expect(page.getByText('Red · Fault')).toHaveCount(0)
  await page.getByLabel('Observed target').selectOption('rack_3_server_2')
  state = 'stale'
  await expect(page.getByText('STALE',{exact:true})).toBeVisible()
  await expect(page.getByText('Red · Fault')).toHaveCount(0)
})

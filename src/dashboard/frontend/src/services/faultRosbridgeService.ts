import * as ROSLIB from 'roslib'
import type { ComponentName } from '../types'

export const indicatorService = {
  name: '/fault_sim/set_indicator',
  type: 'datacenter_fault_interfaces/srv/SetIndicator',
} as const

export interface SetIndicatorRequest {
  server_id: string
  indicator_id: string
  color: { r: number; g: number; b: number; a: number }
}

export interface SetIndicatorResponse {
  success: boolean
  message: string
}

const indicatorIds: Record<ComponentName, string> = {
  Data: 'data',
  Temperature: 'temperature',
  Power: 'power',
  PCIe: 'pcie',
  Memory: 'memory',
  'Overall Status': 'status_strip',
}

export function indicatorIdFor(component: ComponentName): string {
  return indicatorIds[component]
}

export function colorFromHex(hex: string): SetIndicatorRequest['color'] {
  if (!/^#[\da-f]{6}$/i.test(hex)) {
    throw new Error('Select a valid six-digit RGB color.')
  }
  const channel = (start: number) => Number.parseInt(hex.slice(start, start + 2), 16) / 255
  return { r: channel(1), g: channel(3), b: channel(5), a: 1 }
}

const connectionTimeoutMs = 5000
const serviceTimeoutSeconds = 8

export async function setGazeboIndicator(
  request: SetIndicatorRequest,
): Promise<SetIndicatorResponse> {
  if (!request.server_id.trim()) throw new Error('Select a server first.')
  if (!request.indicator_id.trim()) throw new Error('Select an indicator first.')
  for (const [channel, value] of Object.entries(request.color)) {
    if (!Number.isFinite(value) || value < 0 || value > 1) {
      throw new Error(`Color channel ${channel} must be between 0 and 1.`)
    }
  }

  const url = import.meta.env.VITE_ROSBRIDGE_URL || 'ws://127.0.0.1:9090'
  const ros = new ROSLIB.Ros()
  try {
    await new Promise<void>((resolve, reject) => {
      let settled = false
      const finish = (error?: Error) => {
        if (settled) return
        settled = true
        clearTimeout(timer)
        ros.off('connection', onConnection)
        ros.off('error', onError)
        ros.off('close', onClose)
        if (error) reject(error)
        else resolve()
      }
      const onConnection = () => finish()
      const onError = () => finish(new Error('Could not connect to rosbridge.'))
      const onClose = () =>
        finish(new Error('rosbridge disconnected before connecting.'))
      const timer = setTimeout(
        () => finish(new Error(`Timed out connecting to rosbridge at ${url}.`)),
        connectionTimeoutMs,
      )
      ros.on('connection', onConnection)
      ros.on('error', onError)
      ros.on('close', onClose)
      void ros.connect(url).catch(() =>
        finish(new Error('Could not connect to rosbridge.')),
      )
    })

    const service = new ROSLIB.Service<SetIndicatorRequest, SetIndicatorResponse>({
      ros,
      name: indicatorService.name,
      serviceType: indicatorService.type,
    })
    return await new Promise<SetIndicatorResponse>((resolve, reject) => {
      let settled = false
      const finish = (result?: SetIndicatorResponse, error?: Error) => {
        if (settled) return
        settled = true
        ros.off('close', onClose)
        if (error) reject(error)
        else resolve(result!)
      }
      const onClose = () =>
        finish(undefined, new Error('rosbridge disconnected before Gazebo replied.'))
      ros.on('close', onClose)
      service.callService(
        request,
        (response) => finish(response),
        (error) => finish(undefined, new Error(`Gazebo service call failed: ${error}`)),
        serviceTimeoutSeconds,
      )
    })
  } finally {
    // One explicit operator click creates one call. Closing never retries it.
    ros.close()
  }
}

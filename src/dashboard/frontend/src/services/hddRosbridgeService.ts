import * as ROSLIB from 'roslib'

const serviceRoot = '/dashboard/hdd'
const commandType = 'datacenter_server_control/srv/HddDashboardCommand'

export const hddServices = {
  getStatus: { name: `${serviceRoot}/get_status`, type: 'std_srvs/srv/Trigger' },
  prepare: { name: `${serviceRoot}/prepare`, type: commandType },
  approve: { name: `${serviceRoot}/approve`, type: commandType },
  cancel: { name: `${serviceRoot}/cancel`, type: commandType },
} as const

export interface HddCommandRequest {
  bay_id: number
  job_id: string
}

export interface HddCommandResponse {
  success: boolean
  message: string
  job_id: string
}

const jobStates = [
  'IDLE', 'PREPARING', 'AWAITING_APPROVAL', 'RUNNING', 'CANCELLING',
  'CANCELLED', 'FAILED', 'RECOVERY_REQUIRED', 'COMPLETE',
] as const

export interface HddStatus {
  selectable_bays?: boolean
  can_select?: boolean
  target_visible?: boolean
  inspection_target?: string | null
  inspection_message?: string
  inspection?: {
    id: string
    state: string
    report: {
      server_id: string
      aruco_id: number
      capture: string
      frame: string
      width: number
      height: number
      detections: { component: string | null; class_id: number; color: string; confidence: number | null }[]
    } | null
  }
  can_inspect?: boolean
  instance_id?: string
  placed_bays?: number[]
  bay_id: number
  job_id: string
  state: (typeof jobStates)[number]
  stage: string
  message: string
  bay_ready: boolean
  can_prepare: boolean
}

type ServiceResponse = { success: boolean; message: string }
type ServiceAddress = { name: string; type: string }
export type HddCommand = 'prepare' | 'approve' | 'cancel'

async function callService<Request, Response extends ServiceResponse>(
  address: ServiceAddress,
  request: Request,
  signal?: AbortSignal,
): Promise<Response> {
  signal?.throwIfAborted()
  const ros = new ROSLIB.Ros()
  const url = import.meta.env.VITE_ROSBRIDGE_URL || 'ws://127.0.0.1:9090'
  try {
    const response = await new Promise<Response>((resolve, reject) => {
      let settled = false
      let timer = setTimeout(() => fail(new Error('Timed out connecting to rosbridge.')), 4000)
      function cleanup() {
        settled = true
        clearTimeout(timer)
        ros.off('connection', onConnection)
        ros.off('close', onClose)
        ros.off('error', onError)
        signal?.removeEventListener('abort', onAbort)
      }
      function fail(error: Error) {
        if (settled) return
        cleanup()
        reject(error)
      }
      const onClose = () => fail(new Error('Rosbridge disconnected before replying.'))
      const onError = () => fail(new Error('Could not communicate with rosbridge.'))
      const onAbort = () => fail(new DOMException('Request aborted', 'AbortError'))
      function onConnection() {
        clearTimeout(timer)
        timer = setTimeout(() => fail(new Error(`Timed out calling ${address.name}.`)), 6000)
        const service = new ROSLIB.Service<Request, Response>({
          ros, name: address.name, serviceType: address.type,
        })
        service.callService(
          request,
          (result) => {
            if (settled) return
            cleanup()
            resolve(result)
          },
          (error) => fail(new Error(`HDD service call failed: ${error}`)),
          5,
        )
      }
      ros.once('connection', onConnection)
      ros.on('close', onClose)
      ros.on('error', onError)
      signal?.addEventListener('abort', onAbort, { once: true })
      void ros.connect(url).then(() => {
        if (settled) ros.close()
      }, onError)
    })
    if (response?.success !== true) {
      throw new Error(response?.message || 'The HDD coordinator rejected the request.')
    }
    return response
  } finally {
    ros.close()
  }
}

export async function getHddStatus(signal?: AbortSignal): Promise<HddStatus> {
  const response = await callService<Record<string, never>, ServiceResponse>(
    hddServices.getStatus, {}, signal,
  )
  const status: Partial<HddStatus> | null = JSON.parse(response.message)
  if (!status || typeof status.bay_id !== 'number' || !Number.isInteger(status.bay_id)
    || status.bay_id < 0 || status.bay_id > 23 || typeof status.job_id !== 'string'
    || !status.state || !jobStates.includes(status.state)
    || typeof status.stage !== 'string' || typeof status.message !== 'string'
    || typeof status.bay_ready !== 'boolean' || typeof status.can_prepare !== 'boolean'
    || (status.placed_bays !== undefined && (!Array.isArray(status.placed_bays) ||
      !status.placed_bays.every(id => Number.isInteger(id) && id >= 0 && id < 24)))) {
    throw new Error('The HDD coordinator returned invalid status.')
  }
  return status as HddStatus
}

export async function sendHddCommand(command: HddCommand, status: HddStatus): Promise<void> {
  // Prepare creates a job. Approve and Cancel must refer to the displayed job.
  // Send each command once; refresh status if its reply is missing.
  await callService<HddCommandRequest, HddCommandResponse>(hddServices[command], {
    bay_id: status.bay_id,
    job_id: command === 'prepare' ? '' : status.job_id,
  })
}

export async function startInspection(): Promise<void> {
  await callService({ name: '/dashboard/inspection/start', type: 'std_srvs/srv/Trigger' }, {})
}

export async function cancelInspection(): Promise<void> {
  await callService({ name: '/dashboard/inspection/cancel', type: 'std_srvs/srv/Trigger' }, {})
}

export async function selectInspectionTarget(serverId: string): Promise<void> {
  await callService(
    { name: '/dashboard/inspection/select', type: 'datacenter_server_control/srv/InspectionTarget' },
    { server_id: serverId },
  )
}

export async function selectHddBay(bayId: number, completedJob: string): Promise<void> {
  await callService<HddCommandRequest, HddCommandResponse>(
    { name: `${serviceRoot}/select`, type: commandType }, { bay_id: bayId, job_id: completedJob })
}

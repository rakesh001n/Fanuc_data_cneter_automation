import * as ROSLIB from 'roslib'
import { get } from '../store'

export const armJoints = [
  'crx_J1',
  'crx_J2',
  'crx_J3',
  'crx_J4',
  'crx_J5',
  'crx_J6',
] as const

export type ArmJoint = (typeof armJoints)[number]
export type ArmPoseName = 'Home' | 'perception_pose' | 'joint_target'
export type ArmPositions = Record<ArmJoint, number>

export interface ArmCommandStatus {
  request_id: string | null
  state: 'accepted' | 'planning' | 'executing' | 'succeeded' | 'failed'
  message: string
}

export const savedArmPoses: Record<Exclude<ArmPoseName, 'joint_target'>, ArmPositions> = {
  Home: {
    crx_J1: 0,
    crx_J2: 0,
    crx_J3: 0,
    crx_J4: 0,
    crx_J5: 0,
    crx_J6: 0,
  },
  perception_pose: {
    crx_J1: -0.0174533,
    crx_J2: 0.645772,
    crx_J3: -1.71042,
    crx_J4: 3.08923,
    crx_J5: -2.18166,
    crx_J6: -3.1765,
  },
}

const terminalStates = new Set<ArmCommandStatus['state']>(['succeeded', 'failed'])
const connectionTimeoutMs = 5000
// This is a browser status inactivity limit, not a motion timeout.
const statusInactivityMs = 240_000

export function sendArmTarget(
  targetName: ArmPoseName,
  positions: ArmPositions,
  onStatus: (status: ArmCommandStatus) => void,
): Promise<ArmCommandStatus> {
  const values = armJoints.map((joint) => positions[joint])
  const speed = get().settings.speed
  if (values.some((value) => !Number.isFinite(value))) {
    return Promise.reject(new Error('All six joint targets must be finite radians.'))
  }

  const requestId = crypto.randomUUID()
  const url = import.meta.env.VITE_ROSBRIDGE_URL || 'ws://127.0.0.1:9090'
  const ros = new ROSLIB.Ros()

  return new Promise((resolve, reject) => {
    let settled = false
    let timer: ReturnType<typeof setTimeout>
    const finish = (status?: ArmCommandStatus, error?: Error) => {
      if (settled) return
      settled = true
      clearTimeout(timer)
      ros.off('close', onClose)
      statusTopic?.unsubscribe(onMessage)
      commandTopic?.unadvertise()
      ros.close()
      if (error) reject(error)
      else resolve(status!)
    }
    const onClose = () => {
      finish(undefined, new Error('rosbridge disconnected before MoveIt confirmed the target.'))
    }
    const waitForStatus = () => {
      clearTimeout(timer)
      timer = setTimeout(
        () => finish(undefined, new Error('No recent MoveIt status. ROS may still be tracking the move.')),
        statusInactivityMs,
      )
    }
    const onMessage = (message: { data: string }) => {
      let status: ArmCommandStatus
      try {
        status = JSON.parse(message.data) as ArmCommandStatus
      } catch {
        return
      }
      if (status.request_id !== requestId) return
      onStatus(status)
      if (terminalStates.has(status.state)) finish(status)
      else waitForStatus()
    }

    let statusTopic: ROSLIB.Topic<{ data: string }> | undefined
    let commandTopic: ROSLIB.Topic<{ data: string }> | undefined
    timer = setTimeout(
      () => finish(undefined, new Error(`Timed out connecting to rosbridge at ${url}.`)),
      connectionTimeoutMs,
    )

    void ros.connect(url).then(
      () => {
        if (settled) return
        waitForStatus()
        ros.on('close', onClose)
        statusTopic = new ROSLIB.Topic({
          ros,
          name: '/dashboard/move_arm/status',
          messageType: 'std_msgs/msg/String',
          reconnect_on_close: false,
          queue_length: 10,
        })
        commandTopic = new ROSLIB.Topic({
          ros,
          name: '/dashboard/move_arm/command',
          messageType: 'std_msgs/msg/String',
          reconnect_on_close: false,
          queue_size: 1,
        })
        statusTopic.subscribe(onMessage)
        commandTopic.advertise()
        commandTopic.publish({
          data: JSON.stringify({
            request_id: requestId,
            target_name: targetName,
            joint_names: [...armJoints],
            positions: values,
            speed_multiplier: speed,
          }),
        })
      },
      () => finish(undefined, new Error(`Could not connect to rosbridge at ${url}.`)),
    )
  })
}

import { useCallback, useEffect, useRef, useState } from 'react'
import { Badge, Button, KV, Panel } from '../components/common'
import { Rack, Selectors } from '../components/Rack'
import { chassis, driveInfo } from '../config/targets'
import {
  getHddStatus,
  selectHddBay,
  sendHddCommand,
  type HddStatus,
} from '../services/hddRosbridgeService'
import {
  armJoints,
  savedArmPoses,
  sendArmTarget,
  type ArmCommandStatus,
} from '../services/moveitRosbridgeService'
import { resetHddSession, usePlant } from '../store'

export default function HDDMaintenance() {
  const target = usePlant((s) => s.target)
  const info = driveInfo(target)
  const [status, setStatus] = useState<HddStatus | null>(null)
  const [statusError, setStatusError] = useState('')
  const [workflowError, setWorkflowError] = useState('')
  const [busy, setBusy] = useState(false)
  const [planningMessage, setPlanningMessage] = useState('')
  const commandInFlight = useRef(false)

  const refresh = useCallback(async () => {
    try {
      const next = await getHddStatus()
      if (next.instance_id && usePlant.getState().hddInstance !== next.instance_id) {
        resetHddSession(next.instance_id)
      }
      setStatus(next)
      setStatusError('')
      return next
    } catch (error) {
      setStatusError(error instanceof Error ? error.message : 'ROS coordinator unavailable.')
      return null
    }
  }, [])

  useEffect(() => {
    let stopped = false
    let timer: ReturnType<typeof setTimeout>
    const poll = async () => {
      if (!stopped && !commandInFlight.current) await refresh()
      if (!stopped) timer = setTimeout(poll, 1000)
    }
    void poll()
    return () => {
      stopped = true
      clearTimeout(timer)
    }
  }, [refresh])

  const robotSnapshot = async () => {
    const response = await fetch('/monitor-api/robot', {
      cache: 'no-store',
      signal: AbortSignal.timeout(3000),
    })
    if (!response.ok) throw new Error('Robot telemetry is unavailable.')
    return response.json() as Promise<{
      state?: string
      telemetry?: { streams?: { joints?: { state?: string; value?: Record<string, number> } } }
    }>
  }

  const atPerceptionPose = (positions?: Record<string, number>) =>
    !!positions && armJoints.every((joint) =>
      Number.isFinite(positions[joint]) &&
      Math.abs(positions[joint] - savedArmPoses.perception_pose[joint]) <= 0.02)

  async function waitForPerceptionPose() {
    let last = await robotSnapshot()
    if (last.state !== 'live' || last.telemetry?.streams?.joints?.state !== 'live')
      throw new Error('Fresh /joint_states feedback is required before HDD removal.')
    if (!atPerceptionPose(last.telemetry.streams.joints.value)) {
      setPlanningMessage('Moving to perception_pose through MoveIt…')
      const result = await sendArmTarget(
        'perception_pose',
        savedArmPoses.perception_pose,
        (next: ArmCommandStatus) => setPlanningMessage(next.message),
      )
      if (result.state !== 'succeeded') throw new Error(result.message)
    }
    setPlanningMessage('Confirming measured /joint_states at perception_pose…')
    const deadline = Date.now() + 30_000
    while (Date.now() < deadline) {
      last = await robotSnapshot()
      const joints = last.telemetry?.streams?.joints
      if (last.state === 'live' && joints?.state === 'live' && atPerceptionPose(joints.value))
        return
      await new Promise(resolve => setTimeout(resolve, 300))
    }
    throw new Error('MoveIt reported completion, but measured /joint_states did not reach perception_pose.')
  }

  async function waitForEvidence(bayId: number) {
    const deadline = Date.now() + 30_000
    setPlanningMessage(`Waiting for fresh RGB-D evidence for bay ${bayId}…`)
    while (Date.now() < deadline) {
      // The coordinator owns selected-bay ArUco freshness.  The monitor does
      // not receive /targets/bay_marker_id in HDD mode because that topic is
      // only published by the legacy inspection detector.
      const coordinator = await getHddStatus()
      const response = await fetch('/monitor-api/status', {
        cache: 'no-store',
        signal: AbortSignal.timeout(3000),
      })
      if (!response.ok) throw new Error('RGB-D monitor is unavailable.')
      const snapshot = await response.json() as {
        state?: string
        telemetry?: {
          bayId?: number
          streams?: Record<string, { state?: string; value?: unknown }>
        }
      }
      const streams = snapshot.telemetry?.streams ?? {}
      if (
        snapshot.telemetry?.bayId === bayId &&
        coordinator.bay_id === bayId &&
        coordinator.target_visible &&
        streams.rgb?.state === 'live' &&
        streams.rgb.value &&
        streams.depth?.state === 'live' &&
        streams.depth.value
      ) return
      await new Promise(resolve => setTimeout(resolve, 500))
    }
    throw new Error(`No fresh RGB-D evidence for selected bay ${bayId}.`)
  }

  async function startRemoval() {
    if (busy || commandInFlight.current) return
    const bayId = info.marker
    const current = status
    if (!current) {
      setWorkflowError('ROS coordinator is unavailable. Removal was not started.')
      return
    }
    if (!current.selectable_bays || !current.can_select) {
      setWorkflowError('The real HDD coordinator cannot select a bay right now.')
      return
    }
    if (current.state === 'COMPLETE' &&
        !window.confirm('Has the placed drive been cleared from the AMR deck?')) return
    if (current.state !== 'IDLE' && current.state !== 'FAILED' &&
        current.state !== 'CANCELLED' && current.state !== 'COMPLETE') {
      setWorkflowError(`Coordinator is ${current.state}; no new removal was started.`)
      return
    }
    commandInFlight.current = true
    setBusy(true)
    setWorkflowError('')
    try {
      await selectHddBay(bayId, current.state === 'COMPLETE' ? current.job_id : '')
      const selected = await refresh()
      if (!selected || selected.bay_id !== bayId)
        throw new Error(`Coordinator did not confirm selected bay ${bayId}.`)
      await waitForPerceptionPose()
      await waitForEvidence(bayId)
      const ready = await refresh()
      if (!ready || ready.bay_id !== bayId || !ready.can_prepare)
        throw new Error('Coordinator is not ready to Prepare the selected bay.')
      await sendHddCommand('prepare', ready)
      await refresh()
    } catch (error) {
      setWorkflowError(error instanceof Error ? error.message : 'The real HDD workflow failed.')
      await refresh()
    } finally {
      commandInFlight.current = false
      setBusy(false)
      setPlanningMessage('')
    }
  }

  async function command(command: 'approve' | 'cancel') {
    if (!status || busy || commandInFlight.current) return
    commandInFlight.current = true
    setBusy(true)
    setWorkflowError('')
    try {
      await sendHddCommand(command, status)
      await refresh()
    } catch (error) {
      setWorkflowError(error instanceof Error ? error.message : 'The ROS command failed.')
      await refresh()
    } finally {
      commandInFlight.current = false
      setBusy(false)
    }
  }

  const canStart = !statusError && !!status && status.can_select &&
    ['IDLE', 'FAILED', 'CANCELLED', 'COMPLETE'].includes(status.state)
  const canApprove = !statusError && status?.state === 'AWAITING_APPROVAL' &&
    status.bay_id === info.marker && !!status.job_id && status.bay_ready
  const canCancel = !!status?.job_id &&
    ['PREPARING', 'AWAITING_APPROVAL', 'RUNNING', 'CANCELLING'].includes(status.state)
  const rosStage = status?.stage || 'UNAVAILABLE'
  const observedStages = ['PREPRESS', 'EJECTED', 'GRASPED', 'PLACED', 'COMPLETE']
  return (
    <>
      <div className="grid-two">
        <Rack placedBays={status?.placed_bays} />
        <Panel
          title="Removal target"
          extra={
            <Badge tone={info.configured ? 'green' : 'amber'}>
              {info.configured ? 'CONFIGURED' : 'UNAVAILABLE'}
            </Badge>
          }
        >
          <Selectors drive />
          <KV
            pairs={[
              ['Chassis marker', chassis(target).marker],
              ['HDD marker / bay ID', info.marker],
              ['Internal slot', info.slot],
              ['ROS selected bay', status?.bay_id ?? 'Unavailable'],
              ['Destination', 'AMR deck'],
            ]}
          />
          <Button
            variant="default"
            disabled={!info.configured || !canStart || busy}
            onClick={() => void startRemoval()}
          >
            Start Removal
          </Button>
          <Button
            variant="default"
            disabled={busy || !canStart}
            onClick={() => {
              resetHddSession()
              setWorkflowError('')
              void refresh()
            }}
          >
            Reset dashboard session
          </Button>
          <p role={statusError ? 'alert' : undefined}>
            {statusError || planningMessage || (status?.state === 'RECOVERY_REQUIRED'
              ? `Start blocked: ${status.message}`
              : 'Start requires rosbridge, the coordinator, measured perception_pose, and fresh RGB-D evidence.')}
          </p>
          {workflowError && <p role="alert">{workflowError}</p>}
        </Panel>
      </div>
      <div className="grid-two">
        <Panel title="ROS HDD coordinator" extra={<Badge tone={status && !statusError ? 'green' : 'red'}>{status?.state?.replaceAll('_', ' ') ?? 'UNAVAILABLE'}</Badge>}>
          <KV
            pairs={[
              ['ROS job ID', status?.job_id || '—'],
              ['ROS stage', rosStage],
              ['Coordinator message', status?.message || statusError || 'Checking rosbridge and coordinator services…'],
              ['Bay ready', status ? (status.bay_ready ? 'YES' : 'NO') : 'UNKNOWN'],
            ]}
          />
          <div className="controls">
            <Button disabled={!canApprove || busy} onClick={() => void command('approve')}>Approve removal</Button>
            <Button disabled={!canCancel || busy} onClick={() => void command('cancel')}>Cancel removal</Button>
          </div>
          <p>Approval is sent only for the displayed ROS job ID and selected ArUco bay.</p>
        </Panel>
        <Panel title="Observed ROS stages">
          <ol className="stepper">
            {observedStages.map(stage => (
              <li className={rosStage === stage ? 'current' : ''} key={stage}>
                <span>{stage === rosStage ? '●' : '○'}</span>{stage}
              </li>
            ))}
          </ol>
          <small>Stages are read from the coordinator; the browser never advances them.</small>
        </Panel>
      </div>
    </>
  )
}

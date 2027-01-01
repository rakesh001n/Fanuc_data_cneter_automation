import { useEffect, useRef, useState } from 'react'
import { driveInfo, drives, racks, servers } from '../config/targets'
import { getHddStatus, selectHddBay, sendHddCommand, startInspection, type HddCommand, type HddStatus } from '../services/hddRosbridgeService'
import { Badge, Button, Field, KV, Panel } from './common'

const targets = racks.flatMap(rack =>
  servers.flatMap(server => drives.map(drive => ({ rack, server, drive }))),
)

export function LiveHddRemoval() {
  const [status, setStatus] = useState<HddStatus | null>(null)
  const [statusError, setStatusError] = useState('')
  const [commandError, setCommandError] = useState('')
  const [pending, setPending] = useState(false)
  const commandInFlight = useRef(false)

  useEffect(() => {
    if (pending) return
    const controller = new AbortController()
    const { signal } = controller
    let timer: ReturnType<typeof setTimeout>
    async function refresh() {
      try {
        const snapshot = await getHddStatus(signal)
        if (signal.aborted || commandInFlight.current) return
        setStatus(snapshot)
        setStatusError('')
      } catch (error) {
        if (signal.aborted || commandInFlight.current) return
        setStatus(null)
        setStatusError(error instanceof Error ? error.message : 'HDD status is unavailable.')
      }
      timer = setTimeout(refresh, 1200)
    }
    void refresh()
    return () => {
      controller.abort()
      clearTimeout(timer)
    }
  }, [pending])

  async function runCommand(command: HddCommand | 'inspect' | 'select', bayId?: number) {
    if (!status || commandInFlight.current) return
    if (command === 'select' && status.state === 'COMPLETE'
        && !window.confirm('Has the placed drive been cleared from the AMR deck?')) return
    commandInFlight.current = true
    setPending(true)
    setCommandError('')
    try {
      if (command === 'select') await selectHddBay(bayId!, status.state === 'COMPLETE' ? status.job_id : '')
      else if (command === 'inspect') await startInspection()
      else await sendHddCommand(command, status)
    } catch (error) {
      setCommandError(error instanceof Error ? error.message : 'The HDD command could not be confirmed.')
    } finally {
      // A service reply is only an acknowledgement. Reload the ROS job
      // before enabling another command, even if the request timed out.
      setStatus(null)
      commandInFlight.current = false
      setPending(false)
    }
  }

  // Resolve the coordinator's bay independently of the inspection selector.
  const target = status && targets.find(candidate => driveInfo(candidate).marker === status.bay_id)
  const canApprove = status?.state === 'AWAITING_APPROVAL' && status.bay_ready && !!status.job_id
  const canCancel = status && !!status.job_id &&
    ['PREPARING', 'AWAITING_APPROVAL', 'RUNNING'].includes(status.state)
  return (
    <>
    {status?.inspection_target && <Panel title="Status-light inspection (Gazebo)">
      <p>Survey target: {status.inspection_target}</p>
      <p role="status">{status.inspection_message}</p>
      <Button disabled={pending || !status.can_inspect} onClick={() => void runCommand('inspect')}>Start inspection</Button>
    </Panel>}
    <Panel title="HDD removal (Gazebo)" extra={<Badge>{status?.state.replaceAll('_', ' ') ?? 'NO STATUS'}</Badge>}>
      {status?.selectable_bays && <Field label="Removal bay">
        <select value={status.bay_id} disabled={pending || !status.can_select}
          onChange={event => void runCommand('select', Number(event.target.value))}>
          {targets.map(t => <option key={driveInfo(t).marker} value={driveInfo(t).marker}>
            Rack {t.rack} / Server {t.server} / Drive {t.drive}
          </option>)}
        </select>
      </Field>}
      {status && (
        <KV pairs={[
          ['Configured target', target ? `Rack ${target.rack} / Server ${target.server} / Drive ${target.drive}` : 'Unknown location'],
          ['Bay / HDD ArUco ID', status.bay_id],
          ['Job stage', status.stage.replaceAll('_', ' ')],
          ['Job ID', status.job_id || '—'],
        ]} />
      )}
      <p role="status">{status?.message || statusError || 'Checking the Gazebo HDD coordinator…'}</p>
      {status?.selectable_bays && !status.target_visible && status.can_select &&
        <p>Position the wrist camera so it sees the selected drive’s marker and button before preparing removal.</p>}
      {status?.state === 'AWAITING_APPROVAL' && (
        <p>Review <code>/display_planned_path</code> in RViz. Approving starts simulated arm motion.</p>
      )}
      {commandError && <p role="alert">{commandError}</p>}
      <div className="controls">
        <Button disabled={pending || !status?.can_prepare} onClick={() => void runCommand('prepare')}>Prepare</Button>
        <Button disabled={pending || !canApprove} onClick={() => void runCommand('approve')}>Approve removal</Button>
        <Button disabled={pending || !canCancel} onClick={() => void runCommand('cancel')}>Cancel removal</Button>
      </div>
    </Panel>
    </>
  )
}

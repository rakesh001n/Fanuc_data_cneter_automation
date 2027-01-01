import { useEffect, useState } from 'react'
import { IndicatorCrops } from '../components/IndicatorCrops'
import { WristCamera } from '../components/LiveCamera'
import { Badge, Button, Empty, Field, KV, Panel } from '../components/common'
import { chassis, racks, servers } from '../config/targets'
import {
  cancelInspection, getHddStatus, selectInspectionTarget, startInspection, type HddStatus,
} from '../services/hddRosbridgeService'
import { confidenceLabel, useLiveFeed } from '../services/monitorService'
import { json } from '../utils/files'

const targets = racks.flatMap(rack => servers.map(server => chassis({ rack, server })))
const panelIndicators = ['Data', 'Temperature', 'Power', 'PCIe', 'Memory']

function readingFor(
  detections: NonNullable<NonNullable<HddStatus['inspection']>['report']>['detections'],
  component: string,
) {
  const aliases: Record<string, string[]> = {
    Temperature: ['Temperature', 'Temp'],
    PCIe: ['PCIe', 'PCIE'],
  }
  return detections.find(reading => (aliases[component] ?? [component]).includes(reading.component ?? ''))
}

export default function Inspection() {
  const data = useLiveFeed()
  const [status, setStatus] = useState<HddStatus | null>(null)
  const [connectionError, setConnectionError] = useState('')
  const [commandError, setCommandError] = useState('')
  const [submitting, setSubmitting] = useState(false)
  const [rack, setRack] = useState('3')
  const [server, setServer] = useState('2')
  const [targetInitialized, setTargetInitialized] = useState(false)

  useEffect(() => {
    const abort = new AbortController()
    let timer: ReturnType<typeof setTimeout>
    async function poll() {
      try {
        const next = await getHddStatus(abort.signal)
        if (abort.signal.aborted) return
        setStatus(next)
        setConnectionError('')
      } catch (error) {
        if (abort.signal.aborted) return
        setConnectionError(error instanceof Error ? error.message : 'ROS coordinator unavailable.')
      }
      if (!abort.signal.aborted) timer = setTimeout(poll, 1000)
    }
    void poll()
    return () => { abort.abort(); clearTimeout(timer) }
  }, [])

  useEffect(() => {
    if (targetInitialized || !status?.inspection_target) return
    const match = /^rack_(\d+)_server_(\d+)$/.exec(status.inspection_target)
    if (match) {
      setRack(match[1])
      setServer(match[2])
    }
    setTargetInitialized(true)
  }, [status, targetInitialized])

  async function request(command: () => Promise<void>) {
    setSubmitting(true)
    setCommandError('')
    try {
      await command()
      setStatus(await getHddStatus())
    } catch (error) {
      setCommandError(error instanceof Error ? error.message : 'Inspection service failed.')
    } finally {
      setSubmitting(false)
    }
  }

  async function selectServer(nextRack = rack, nextServer = server) {
    const serverId = `rack_${nextRack}_server_${nextServer}`
    setSubmitting(true)
    setCommandError('')
    try {
      await selectInspectionTarget(serverId)
      setStatus(await getHddStatus())
    } catch (error) {
      setCommandError(error instanceof Error ? error.message : 'Could not select the ROS inspection target.')
    } finally {
      setSubmitting(false)
    }
  }

  const target = targets.find(entry => entry.id === status?.inspection_target)
  const job = status?.inspection
  const report = job?.report
  const observed = data.state === 'live' && target
    ? data.servers?.find(server => server.id === target.id && server.marker === target.marker)
    : undefined
  const regions = observed?.regions?.map(region => ({ ...region, server: observed.id })) ?? []
  const detections = report?.detections ?? []
  const allGreen = panelIndicators.every(component => {
    const reading = readingFor(detections, component)
    return reading?.color === 'GREEN'
  })
  const outcome = detections.some(reading => reading.color === 'RED') ? 'Fault detected'
    : allGreen ? 'All five panel indicators green' : 'Inconclusive'
  const unavailable = connectionError || !target
  const roiMessage = data.state !== 'live'
    ? `Status detector: ${data.state}. ${data.detail ?? 'No current report.'}`
    : !observed
      ? `${target?.id ?? 'Configured chassis'} · marker ${target?.marker ?? '—'} was not detected in this capture.`
      : !data.matchedRgb
        ? 'The matching RGB frame is not available for this detector capture.'
        : !regions.length
          ? 'The chassis was detected, but no indicator regions were reported.'
          : ''

  return <>
    <div className="grid-wide">
      {target ? <WristCamera target={target} data={data} /> :
        <Panel title="Wrist camera"><Empty>Waiting for the ROS inspection target.</Empty></Panel>}
      <Panel title="Inspection controls" extra={<Badge>ROS · GAZEBO</Badge>}>
        <p>MoveIt verifies the perception pose. The inspection then waits for a fresh detection of the configured chassis from the wrist camera.</p>
        <div className="selectors">
          <Field label="Rack">
            <select aria-label="Inspection rack" value={rack}
              disabled={submitting || job?.state === 'RUNNING'}
              onChange={event => {
                const next = event.target.value
                setRack(next)
                void selectServer(next, server)
              }}>
              {racks.map(value => <option key={value} value={value}>{`Rack ${value}`}</option>)}
            </select>
          </Field>
          <Field label="Server">
            <select aria-label="Inspection server" value={server}
              disabled={submitting || job?.state === 'RUNNING'}
              onChange={event => {
                const next = event.target.value
                setServer(next)
                void selectServer(rack, next)
              }}>
              {servers.map(value => <option key={value} value={value}>{`Server ${value}`}</option>)}
            </select>
          </Field>
        </div>
        <KV pairs={[
          ['Configured chassis', target?.id ?? 'Unavailable'],
          ['Expected ArUco marker', target?.marker ?? '—'],
          ['ROS inspection ID', job?.id || '—'],
          ['Inspection state', job?.state ?? 'UNAVAILABLE'],
        ]} />
        <div className="actions">
          <Button disabled={!!unavailable || submitting || !job || !status?.can_inspect}
            onClick={() => void request(startInspection)}>Start Inspection</Button>
          <Button disabled={!!unavailable || submitting || job?.state !== 'RUNNING'}
            onClick={() => void request(cancelInspection)}>Cancel inspection</Button>
        </div>
        <p role={connectionError || commandError ? 'alert' : 'status'}>
          {commandError || connectionError || status?.inspection_message || 'Waiting for ROS coordinator.'}
        </p>
      </Panel>
    </div>
    <Panel title="Live indicator regions of interest">
      {observed && regions.length ? <>
        <p>{observed.id} · marker {observed.marker} · ROS capture {data.capture} s</p>
        <IndicatorCrops data={data} regions={regions} />
      </> : <Empty>{roiMessage || 'No current indicator regions for the configured chassis.'}</Empty>}
    </Panel>
    <Panel title="ROS inspection report" extra={job && report
      ? <Button onClick={() => json(job.id, { id: job.id, result: outcome, ...report })}>Export JSON</Button>
      : undefined}>
      {report ? <>
        <div className="grid-two">
          <div>
            <h3>System status</h3>
            <KV pairs={panelIndicators.map(component => {
              const reading = readingFor(detections, component)
              return [component, reading?.color ?? 'Not observed']
            })} />
          </div>
          <div>
            <h3>Overall status</h3>
            <KV pairs={[
              ['Result', outcome],
              ['Server', report.server_id],
              ['Observed marker', report.aruco_id],
              ['Capture (ROS seconds)', report.capture],
            ]} />
          </div>
        </div>
        <div className="table-wrap"><table>
          <thead><tr><th>Indicator</th><th>Observed color</th><th>Confidence</th></tr></thead>
          <tbody>{report.detections.map((reading, index) => <tr key={index}>
            <td>{reading.component ?? `Class ${reading.class_id}`}</td>
            <td>{reading.color}</td><td>{confidenceLabel(reading.confidence)}</td>
          </tr>)}</tbody>
        </table></div>
      </> : <Empty>No completed ROS inspection report. {status?.inspection_message}</Empty>}
    </Panel>
  </>
}

import { useEffect, useState } from 'react'
import { Badge, Button, Empty, Field, KV, Panel } from '../components/common'
import { ManipulatorView } from '../components/ManipulatorView'
import { Trend } from '../components/Trend'
import {
  armJoints,
  type ArmPoseName,
  type ArmPositions,
  savedArmPoses,
  sendArmTarget,
} from '../services/moveitRosbridgeService'
import { useLiveFeed } from '../services/monitorService'

const arm = Array.from({length: 6}, (_, i) => `crx_J${i + 1}`)
const degrees = (radians: number) => radians * 180 / Math.PI

function useJointLimits() {
  const [limits, setLimits] = useState<Record<string, [number, number]>>({})
  useEffect(() => {
    const controller = new AbortController()
    async function load() {
      const response = await fetch('/robot/amr.urdf', {signal: controller.signal})
      if (!response.ok) return
      const xml = new DOMParser().parseFromString(await response.text(), 'application/xml')
      const ranges: typeof limits = {}
      for (const name of arm) {
        const node = xml.querySelector(`joint[name="${name}"] > limit`)
        if (!node?.hasAttribute('lower') || !node.hasAttribute('upper')) continue
        const lo = degrees(Number(node.getAttribute('lower')))
        const hi = degrees(Number(node.getAttribute('upper')))
        if (Number.isFinite(lo) && Number.isFinite(hi) && hi > lo) ranges[name] = [lo, hi]
      }
      if (!controller.signal.aborted) setLimits(ranges)
    }
    // Joint readings remain usable without exported visual assets.
    void load().catch(() => {})
    return () => controller.abort()
  }, [])
  return limits
}

export default function RobotMonitoring() {
  const data = useLiveFeed('robot')
  const limits = useJointLimits()
  const [selected, select] = useState('all')
  const [preview, setPreview] = useState<ArmPositions | null>(null)
  const [previewName, setPreviewName] = useState<ArmPoseName>('joint_target')
  const [previewVisible, setPreviewVisible] = useState(false)
  const [sending, setSending] = useState(false)
  const [moveStatus, setMoveStatus] = useState(
    'Choose a pose or adjust a slider. Preview does not command ROS.',
  )
  const streams = data.telemetry?.streams
  const joints = streams?.joints
  const tcp = streams?.tcp
  const fallback = data.state === 'disconnected' ? 'disconnected' : 'waiting'
  const jointState = joints?.state ?? fallback
  const series = selected === 'all' ? arm : [selected]
  const history = data.telemetry?.history ?? []
  const measured = joints?.state === 'live' ? joints.value : undefined
  const shownTarget = preview ?? Object.fromEntries(
    armJoints.map((joint) => [joint, measured?.[joint] ?? 0]),
  ) as ArmPositions
  const choosePose = (name: Exclude<ArmPoseName, 'joint_target'>) => {
    setPreview({ ...savedArmPoses[name] })
    setPreviewName(name)
    setPreviewVisible(true)
    setMoveStatus(`${name} selected for local preview. Click Send to Gazebo to move.`)
  }
  const sendPreview = async () => {
    if (!preview) return
    setSending(true)
    setPreviewVisible(false)
    setMoveStatus('Connecting to rosbridge; no motion is confirmed yet.')
    try {
      const terminal = await sendArmTarget(previewName, preview, (status) => {
        setMoveStatus(`${status.state}: ${status.message}`)
      })
      setMoveStatus(`${terminal.state}: ${terminal.message}`)
      if (terminal.state === 'failed') setPreviewVisible(true)
    } catch (error) {
      setPreviewVisible(true)
      setMoveStatus(error instanceof Error ? error.message : 'MoveIt request failed.')
    } finally {
      setSending(false)
    }
  }
  return <>
    <p><code>/joint_states</code> · {jointState.toUpperCase()}{joints?.capture && ` · ROS ${joints.capture} s`}</p>
    <div className="grid-two">
    <Panel title="MoveIt control preview" extra={<Badge tone={previewVisible ? 'amber' : 'green'}>{previewVisible ? 'PREVIEW ONLY' : 'MEASURED'}</Badge>}>
      <p>Preset and slider changes only preview the arm locally. The robot moves only after <b>Send to Gazebo</b>.</p>
      <div className="actions">
        <Button onClick={() => choosePose('Home')}>Home pose</Button>
        <Button onClick={() => choosePose('perception_pose')}>Perception pose</Button>
        <Button
          variant="default"
          disabled={!preview || sending}
          onClick={() => void sendPreview()}
        >
          {sending ? 'Sending to MoveIt…' : 'Send to Gazebo'}
        </Button>
        <Button
          disabled={sending || !preview}
          onClick={() => {
            setPreview(null)
            setPreviewVisible(false)
            setPreviewName('joint_target')
            setMoveStatus('Preview cleared; showing measured /joint_states pose.')
          }}
        >
          Clear preview
        </Button>
      </div>
      <div className="moveit-slider-grid">
        {armJoints.map((joint) => {
          const range = limits[joint] ?? [-360, 360]
          const angle = degrees(shownTarget[joint])
          return (
            <Field key={joint} label={`${joint} target · ${angle.toFixed(1)}°`}>
              <input
                aria-label={`${joint} target`}
                type="range"
                min={range[0]}
                max={range[1]}
                step="1"
                value={Math.min(range[1], Math.max(range[0], angle))}
                disabled={sending}
                onChange={(event) => {
                  const base = preview ?? Object.fromEntries(
                    armJoints.map((name) => [name, measured?.[name] ?? 0]),
                  ) as ArmPositions
                  setPreview({
                    ...base,
                    [joint]: Number(event.target.value) * Math.PI / 180,
                  })
                  setPreviewName('joint_target')
                  setPreviewVisible(true)
                  setMoveStatus('Slider target preview only; no ROS command sent.')
                }}
              />
            </Field>
          )
        })}
      </div>
      <p role="status" aria-live="polite">{moveStatus}</p>
    </Panel>
    <ManipulatorView data={data} previewJointValues={previewVisible ? shownTarget : null}/>
    </div>
    <div className="joint-grid">{arm.map(name => {
      const position = joints?.value?.[name]
      const velocity = streams?.velocities?.capture === joints?.capture ? streams?.velocities?.value?.[name] : undefined
      const angle = position === undefined ? undefined : degrees(position)
      const range = limits[name]
      return <div className="metric" key={name}>
        <div className="row between"><b>{name}</b><Badge>{angle === undefined && jointState === 'live' ? 'NO READING' : jointState.toUpperCase()}</Badge></div>
        <strong>{angle === undefined ? '—' : `${angle.toFixed(2)}°`}</strong>
        <small>{velocity === undefined ? 'Velocity unavailable' : `${degrees(velocity).toFixed(2)}°/s`}</small>
        {range && <><small>Limits {range[0].toFixed(1)}° to {range[1].toFixed(1)}°</small>
          {angle !== undefined && <progress aria-label={`${name} position within limits`} max={range[1]-range[0]} value={angle-range[0]}/>}</>}
      </div>
    })}</div>
      <Panel title="Joint position history" extra={<Badge>{jointState.toUpperCase()}</Badge>}>
        <Field label="Chart range by joint"><select value={selected} onChange={e => select(e.target.value)}>
          <option value="all">All six joints</option>{arm.map(name => <option key={name}>{name}</option>)}
        </select></Field>
        {history.length ? <Trend data={history} series={series} unit="°" timeSeries/> : <Empty>No joint samples yet.</Empty>}
        <small>Last 30 s of observations · ROS time (s) · position (°). Select one joint to zoom its range.</small>
        {selected === 'all' && <div className="legend">J1 yellow · J2 blue · J3 green · J4 violet · J5 pink · J6 amber</div>}
      </Panel>
    <div className="grid-two">
      <Panel title="End-effector pose" extra={<Badge>{(tcp?.state ?? fallback).toUpperCase()}</Badge>}>
        <code>base_link → grasp_tcp{tcp?.capture && ` · ROS ${tcp.capture} s`}</code>
        {tcp?.value ? <KV pairs={['X', 'Y', 'Z', 'Roll', 'Pitch', 'Yaw'].map((label, i) =>
          [label, `${tcp.value![i].toFixed(2)} ${i < 3 ? 'mm' : '°'}`])}/> : <Empty>No current tool transform.</Empty>}
      </Panel>
      <Panel title="Bay feedback">
        <KV pairs={[
          ['Monitored bay', data.telemetry?.bayId ?? '—'],
          ['Bay state', `${streams?.bay?.value ?? '—'} · ${streams?.bay?.state ?? fallback}`],
          ['Contact', `${streams?.contact?.value ?? '—'} · ${streams?.contact?.state ?? fallback}`],
          ['Button force', streams?.force?.value == null ? `— · ${streams?.force?.state ?? fallback}` : `${streams.force.value.toFixed(2)} N · ${streams.force.state}`],
        ]}/>
      </Panel>
    </div>
  </>
}

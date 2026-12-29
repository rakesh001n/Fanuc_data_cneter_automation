import {
  Activity,
  CircuitBoard,
  Database,
  MemoryStick,
  PlugZap,
  Thermometer,
  Timer,
} from 'lucide-react'
import { chassis, location } from '../config/targets'
import { stages } from '../mocks/data'
import { cancel } from '../services/taskService'
import { readingsFor } from '../services/visionService'
import { usePlant } from '../store'
import type { Indicator, MaintenanceJob } from '../types'
import { clock, duration } from '../utils/files'
import { Badge, Button, Empty, Panel, useClock } from './common'

const icons = [
  Database,
  Thermometer,
  PlugZap,
  CircuitBoard,
  MemoryStick,
  Activity,
]
export function ReadingList({ readings }: { readings: Indicator[] }) {
  return (
    <div>
      {readings.map((r, i) => {
        const Icon = icons[i]
        const healthy = r.color === 'Green',
          tone = healthy ? 'green' : r.color === 'Red' ? 'red' : 'amber'
        return (
          <div className="reading" key={r.component}>
            <div className="iconbox">
              <Icon size={16} />
            </div>
            <div className="grow">
              <b>{r.component}</b>
              <small>
                {r.color} · {r.time ? clock(r.time) : 'No observation'}
              </small>
            </div>
            <div className="text-right">
              <span className={`tone-${tone}`}>
                {healthy ? 'Healthy' : r.color === 'Red' ? 'Fault' : r.color}
              </span>
              <small>
                {r.confidence === null ? '—' : `${r.confidence}% conf.`}
              </small>
            </div>
          </div>
        )
      })}
    </div>
  )
}
export function Health() {
  const t = usePlant((s) => s.target)
  usePlant((s) => s.readings)
  return (
    <Panel title="Server health" extra={<Badge tone="blue">VISION</Badge>}>
      <div className="target-heading">
        <strong>{location(t)}</strong>
        <code>ArUco {chassis(t).marker}</code>
      </div>
      <ReadingList readings={readingsFor(t)} />
    </Panel>
  )
}
export function TaskPanel() {
  const { active, pending, recovery } = usePlant()
  const now = useClock(),
    job = active ?? pending
  return (
    <Panel
      title="Current maintenance task"
      extra={
        <Badge tone={recovery ? 'red' : job ? 'yellow' : ''}>
          {recovery ? 'RECOVERY REQUIRED' : job ? 'IN PROGRESS' : 'STANDBY'}
        </Badge>
      }
    >
      {job ? (
        <>
          <div className="row between">
            <strong>{job.operation}</strong>
            <code>{duration(now - job.start)}</code>
          </div>
          <p>
            {location(job.target)} · {job.id}
          </p>
          <progress value={job.index} max={stages[job.operation].length - 1} />
          <div className="row between">
            <span>{stages[job.operation][job.index]}</span>
            <Button onClick={cancel}>Cancel task</Button>
          </div>
        </>
      ) : (
        <div className="idle">
          <Timer size={24} />
          <div>
            <b>
              {recovery ? 'Drive held · recovery required' : 'Ready for a job'}
            </b>
            <small>
              {recovery
                ? 'Automatic reset is locked.'
                : 'Choose a workflow or enter a command below.'}
            </small>
          </div>
        </div>
      )}
    </Panel>
  )
}
export function Stepper({
  job,
  operation,
}: {
  job?: MaintenanceJob | null
  operation: MaintenanceJob['operation']
}) {
  return (
    <ol className={`stepper ${operation === 'Inspection' ? 'vertical' : ''}`}>
      {stages[operation].map((s, i) => {
        const failedMarker =
          job?.scenario === 'Missing marker' &&
          job.result === 'Inconclusive' &&
          i === 2
        return (
          <li
            key={s}
            className={
              failedMarker
                ? 'interrupted'
                : job && i <= job.index
                  ? i === job.index && !job.result
                    ? 'current'
                    : 'done'
                  : ''
            }
          >
            <span>{String(i + 1).padStart(2, '0')}</span>
            {failedMarker ? 'Marker not found' : s}
          </li>
        )
      })}
    </ol>
  )
}
export function Events() {
  const events = usePlant((s) => s.events)
  return (
    <Panel title="System events" extra={<Badge>LOCAL LOG</Badge>}>
      {events.length ? (
        events.slice(0, 4).map((e, i) => (
          <div className="event" key={`${e.at}-${i}`}>
            <i className="dot blue" />
            <span>{e.text}</span>
            <code>{clock(e.at)}</code>
          </div>
        ))
      ) : (
        <Empty>No events yet.</Empty>
      )}
    </Panel>
  )
}

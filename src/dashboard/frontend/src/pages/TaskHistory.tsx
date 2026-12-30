import { useState } from 'react'
import {
  Badge,
  Button,
  Empty,
  Field,
  KV,
  Modal,
  Panel,
} from '../components/common'
import { Evidence } from '../components/Camera'
import { chassis, initialTarget, location } from '../config/targets'
import { usePlant } from '../store'
import type { MaintenanceJob, Result } from '../types'
import { clock, csv, duration, json } from '../utils/files'
import {
  Bar,
  BarChart,
  ResponsiveContainer,
  Tooltip,
  XAxis,
  YAxis,
} from 'recharts'

const results: Result[] = [
  'Completed',
  'Failed',
  'Cancelled',
  'Inconclusive',
  'Recovery Required',
]
export default function TaskHistory() {
  const history = usePlant((s) => s.history)
  const [q, query] = useState(''),
    [op, operation] = useState('All'),
    [status, outcome] = useState('All'),
    [from, since] = useState(''),
    [to, until] = useState(''),
    [detail, open] = useState<MaintenanceJob | null>(null)
  const list = history.filter(
    (j) =>
      j.target.rack === initialTarget.rack && j.target.server === initialTarget.server &&
      (op === 'All' || j.operation === op) &&
      (status === 'All' || status === j.result) &&
      (!from || j.start >= new Date(from + 'T00:00:00').getTime()) &&
      (!to || j.start <= new Date(to + 'T23:59:59.999').getTime()) &&
      [j.id, j.command, j.operator, chassis(j.target).id, j.result]
        .join(' ')
        .toLowerCase()
        .includes(q.toLowerCase()),
  )
  const headers = [
    'Job ID',
    'Operation',
    'Rack',
    'Server',
    'HDD bay',
    'Start',
    'Duration',
    'Result',
    'Operator',
  ]
  const cells = (j: MaintenanceJob) => [
    j.id,
    j.operation,
    j.target.rack,
    j.target.server,
    j.operation === 'HDD removal' ? j.target.drive : '—',
    new Date(j.start).toLocaleString(),
    duration((j.end ?? j.start) - j.start),
    j.result ?? '',
    j.operator,
  ]
  return (
    <>
      <Panel
        title="Job archive"
        extra={
          <Button
            onClick={() => csv('task-history', [headers, ...list.map(cells)])}
          >
            Export CSV
          </Button>
        }
      >
        <div className="controls">
          <Field label="Search">
            <input
              placeholder="Job ID, target, operator…"
              value={q}
              onChange={(e) => query(e.target.value)}
            />
          </Field>
          <Field label="Operation">
            <select value={op} onChange={(e) => operation(e.target.value)}>
              {['All', 'Inspection', 'HDD removal'].map((x) => (
                <option key={x}>{x}</option>
              ))}
            </select>
          </Field>
          <Field label="Result">
            <select value={status} onChange={(e) => outcome(e.target.value)}>
              {['All', ...results].map((x) => (
                <option key={x}>{x}</option>
              ))}
            </select>
          </Field>
          <Field label="From">
            <input
              type="date"
              value={from}
              onChange={(e) => since(e.target.value)}
            />
          </Field>
          <Field label="To">
            <input
              type="date"
              value={to}
              onChange={(e) => until(e.target.value)}
            />
          </Field>
        </div>
        <div className="table-wrap">
          <table>
            <thead>
              <tr>
                {[...headers, 'Details'].map((h) => (
                  <th key={h}>{h}</th>
                ))}
              </tr>
            </thead>
            <tbody>
              {list.map((j) => (
                <tr key={j.id} onClick={() => open(j)}>
                  {cells(j).map((c, i) => (
                    <td key={i}>
                      {i === 7 ? (
                        <Badge tone={c === 'Completed' ? 'green' : 'amber'}>
                          {c}
                        </Badge>
                      ) : (
                        c
                      )}
                    </td>
                  ))}
                  <td>
                    <Button onClick={() => open(j)}>Details</Button>
                  </td>
                </tr>
              ))}
            </tbody>
          </table>
        </div>
        {!list.length && <Empty>No jobs match these filters.</Empty>}
      </Panel>
      <Panel
        title="Outcome distribution"
        extra={<Badge>{list.length} JOBS</Badge>}
      >
        <div className="trend">
          <ResponsiveContainer width="100%" height="100%">
            <BarChart
              data={results.map((name) => ({
                name,
                count: list.filter((j) => j.result === name).length,
              }))}
            >
              <XAxis dataKey="name" fontSize={11} />
              <YAxis width={25} allowDecimals={false} />
              <Tooltip />
              <Bar dataKey="count" fill="#c9ac28" maxBarSize={40} />
            </BarChart>
          </ResponsiveContainer>
        </div>
      </Panel>
      <Modal
        drawer
        open={!!detail}
        onClose={() => open(null)}
        title={detail?.id ?? 'Job details'}
        description="Local job record and captured evidence"
      >
        {detail && (
          <>
            <KV
              pairs={[
                ['Command', detail.command],
                ['Target', location(detail.target)],
                ['Result', detail.result],
                ['Faults', detail.report?.faults.join(', ') || 'None recorded'],
                ['Failure reason', detail.reason || '—'],
              ]}
            />
            <h3>Execution timeline</h3>
            {detail.timeline.map((s, i) => (
              <div className="event" key={i}>
                <i className="dot blue" />
                <span>{s.stage}</span>
                <code>{clock(s.at)}</code>
              </div>
            ))}
            <h3>Evidence</h3>
            {detail.evidence ? (
              <Evidence f={detail.evidence} />
            ) : (
              <Empty>No image stored for this seed record.</Empty>
            )}
            <Button onClick={() => json(detail.id, detail)}>
              Export job JSON
            </Button>
          </>
        )}
      </Modal>
    </>
  )
}

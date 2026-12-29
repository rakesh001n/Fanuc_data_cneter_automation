import { useState } from 'react'
import { Download, ScanLine } from 'lucide-react'
import { CameraViewer, Evidence } from '../components/Camera'
import { Badge, Button, Empty, Field, KV, Panel } from '../components/common'
import { ReadingList, Stepper } from '../components/Operations'
import { Rack, Selectors } from '../components/Rack'
import { chassis, location } from '../config/targets'
import { scenarios } from '../mocks/data'
import { blocked, cancel, start } from '../services/taskService'
import { usePlant } from '../store'
import type { MaintenanceJob, Scenario } from '../types'
import { clock, duration, json } from '../utils/files'

export function Report({ job }: { job: MaintenanceJob }) {
  const report = job.report
  return (
    <Panel
      title="Inspection report"
      extra={
        <Button onClick={() => json(job.id, job)}>
          <Download size={14} />
          Export JSON
        </Button>
      }
    >
      <KV
        pairs={[
          ['Job ID', job.id],
          ['Server', chassis(job.target).id],
          ['Timestamp', clock(job.end ?? job.start)],
          ['Duration', duration((job.end ?? job.start) - job.start)],
          ['Server health', report?.health ?? job.result],
          ['Detected faults', report?.faults.join(', ') || 'None reported'],
        ]}
      />
      {job.reason && <p className="warning">{job.reason}</p>}
      {report && (
        <>
          <ReadingList readings={report.readings} />
          <Evidence f={report.frame} />
        </>
      )}
    </Panel>
  )
}
export default function Inspection() {
  const { target, active, settings, history } = usePlant()
  const [distance, setDistance] = useState(settings.distance),
    [scenario, choose] = useState<Scenario>('Nominal')
  const last = history.find(
    (j) =>
      j.operation === 'Inspection' &&
      j.report &&
      chassis(j.target).id === chassis(target).id,
  )
  const job = active?.operation === 'Inspection' ? active : last
  return (
    <>
      <div className="grid-wide">
        <CameraViewer />
        <Panel title="Inspection controls" extra={<ScanLine size={17} />}>
          <Selectors />
          <KV pairs={[['Chassis marker', chassis(target).marker]]} />
          <Field label="Inspection distance (mm)">
            <input
              type="number"
              min="100"
              max="500"
              value={distance}
              onChange={(e) => setDistance(Number(e.target.value))}
            />
          </Field>
          <Field label="Vision scenario">
            <select
              value={scenario}
              onChange={(e) => choose(e.target.value as Scenario)}
            >
              {scenarios.map((s) => (
                <option key={s}>{s}</option>
              ))}
            </select>
          </Field>
          <div className="actions">
            <Button
              variant="default"
              disabled={!!blocked()}
              onClick={() => start('Inspection', target, scenario, distance)}
            >
              Start Inspection
            </Button>
            <Button
              disabled={active?.operation !== 'Inspection'}
              onClick={cancel}
            >
              Cancel inspection
            </Button>
          </div>
          {blocked() && <small>{blocked()}</small>}
        </Panel>
      </div>
      <div className="grid-two">
        <Rack />
        <Panel
          title="Inspection sequence"
          extra={<Badge>{job ? location(job.target) : 'IDLE'}</Badge>}
        >
          <Stepper operation="Inspection" job={job} />
        </Panel>
      </div>
      <div className="grid-two">
        <Panel title="Positioning telemetry">
          <KV
            pairs={[
              ['Marker ID', chassis(job?.target ?? target).marker],
              [
                'Camera distance',
                job && job.index >= 6 ? `${job.distance} mm` : '—',
              ],
              ['Position error', job && job.index >= 6 ? '3.2 mm' : '—'],
              ['Orientation error', job && job.index >= 6 ? '1.1°' : '—'],
              [
                'Detection confidence',
                job && job.index >= 2 && job.scenario !== 'Missing marker'
                  ? '98%'
                  : '—',
              ],
            ]}
          />
        </Panel>
        {last ? (
          <Report job={last} />
        ) : (
          <Panel title="Inspection report">
            <Empty>
              Complete an inspection for this server to review and export its
              evidence.
            </Empty>
          </Panel>
        )}
      </div>
    </>
  )
}

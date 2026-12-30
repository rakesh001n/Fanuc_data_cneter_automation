import { useState } from 'react'
import { Download, ScanLine } from 'lucide-react'
import { CameraImage, WristCamera } from '../components/LiveCamera'
import { Badge, Button, Empty, Field, KV, Panel } from '../components/common'
import { ReadingList, Stepper } from '../components/Operations'
import { Rack, Selectors } from '../components/Rack'
import { chassis, location } from '../config/targets'
import { scenarios } from '../mocks/data'
import { blocked, cancel, startInspectionAtPerception } from '../services/taskService'
import { useLiveFeed, type Snapshot } from '../services/monitorService'
import { usePlant } from '../store'
import type { MaintenanceJob, Scenario } from '../types'
import { clock, duration, json } from '../utils/files'

export function Report({ job, data }: { job: MaintenanceJob; data: Snapshot }) {
  const report = job.report
  return (
    <Panel
      title="Mock inspection report"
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
          <p>Current wrist RGB · live view, not an archived report image</p>
          <CameraImage data={data} source="rgb" />
        </>
      )}
    </Panel>
  )
}
export default function Inspection() {
  const data = useLiveFeed()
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
        <WristCamera target={chassis(target)} data={data} />
        <Panel title="Inspection controls" extra={<ScanLine size={17} />}>
          <p>Start checks the measured arm pose and moves Gazebo to perception_pose if needed, then runs the selected simulation scenario.</p>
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
              onClick={() => void startInspectionAtPerception(target, scenario, distance)}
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
          {active?.posePreparation && <p role="status">{active.posePreparation} Cancelling prevents the inspection from continuing; it does not stop an arm move already sent.</p>}
          {!active && history[0]?.operation === 'Inspection' && history[0].result === 'Failed' &&
            <p role="alert">{history[0].reason}</p>}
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
          <Report job={last} data={data} />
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

import { useState } from 'react'
import { Link } from 'react-router-dom'
import {
  Badge,
  Button,
  Empty,
  Field,
  Panel,
  useClock,
} from '../components/common'
import { Rack, Selectors } from '../components/Rack'
import { chassis, components } from '../config/targets'
import { scenarios } from '../mocks/data'
import { inject, resetFault } from '../services/faultService'
import { blocked, start } from '../services/taskService'
import { readingsFor } from '../services/visionService'
import { usePlant } from '../store'
import type { ComponentName, Scenario } from '../types'
import { clock, duration } from '../utils/files'
import {
  colorFromHex,
  indicatorIdFor,
  setGazeboIndicator,
} from '../services/faultRosbridgeService'

export default function FaultSimulation() {
  const { target, faults, history } = usePlant(),
    id = chassis(target).id,
    now = useClock()
  const [component, pick] = useState<ComponentName>('Memory'),
    [fault, toggle] = useState(true),
    [rgb, color] = useState('#ef4444'),
    [scenario, choose] = useState<Scenario>('Nominal')
  const [rosStatus, reportRos] = useState('Gazebo fault service not called.')
  const [rosBusy, setRosBusy] = useState(false)
  const active = faults.filter(
    (f) => f.fault && f.serverId === id,
  )
  const observations = readingsFor(target)
  return (
    <>
      <div className="grid-two">
        <Rack />
        <Panel
          title="Indicator laboratory"
          extra={<Badge tone="amber">SIMULATION</Badge>}
        >
          <Selectors />
          <div className="selectors">
            <Field label="Indicator">
              <select
                value={component}
                onChange={(e) => pick(e.target.value as ComponentName)}
              >
                {components.map((c) => (
                  <option key={c}>{c}</option>
                ))}
              </select>
            </Field>
            <Field label="Injected state">
              <select
                value={fault ? 'Fault' : 'Healthy'}
                onChange={(e) => {
                  const v = e.target.value === 'Fault'
                  toggle(v)
                  color(v ? '#ef4444' : '#22c55e')
                }}
              >
                <option>Fault</option>
                <option>Healthy</option>
              </select>
            </Field>
            <Field label="RGB color">
              <input
                type="color"
                value={rgb}
                onChange={(e) => color(e.target.value)}
              />
            </Field>
          </div>
          <div className="actions">
            <Button
              variant="default"
              onClick={() => inject(target, component, fault, rgb)}
            >
              Inject Fault
            </Button>
            <Button onClick={() => resetFault(id, component)}>
              Reset indicator
            </Button>
            <Button onClick={() => resetFault(id)}>Reset server</Button>
            <Button onClick={() => resetFault()}>Reset all</Button>
          </div>
          <div className="actions">
            <Button
              disabled={rosBusy}
              onClick={async () => {
                setRosBusy(true)
                reportRos('Connecting to rosbridge; sending one explicit request…')
                try {
                  const response = await setGazeboIndicator({
                    server_id: id,
                    indicator_id: indicatorIdFor(component),
                    color: colorFromHex(rgb),
                  })
                  reportRos(
                    response.success
                      ? `Gazebo updated: ${response.message}`
                      : `Gazebo rejected request: ${response.message}`,
                  )
                } catch (error) {
                  reportRos(
                    error instanceof Error
                      ? error.message
                      : 'Gazebo service call failed.',
                  )
                } finally {
                  setRosBusy(false)
                }
              }}
            >
              {rosBusy ? 'Applying to Gazebo…' : 'Apply to Gazebo'}
            </Button>
            <small role="status" aria-live="polite">{rosStatus}</small>
          </div>
          <p>For camera-based results after applying a fault to Gazebo, open <Link to="/demo/inspection">Server Inspection</Link>.</p>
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
          <Button
            disabled={!!blocked()}
            onClick={() => start('Inspection', target, scenario)}
          >
            Run mock inspection
          </Button>
          {blocked() && <small>{blocked()}</small>}
        </Panel>
      </div>
      <Panel
        title={`Active faults · rack ${target.rack}`}
        extra={<Badge>{active.length} ACTIVE</Badge>}
      >
        {active.length ? (
          <div className="table-wrap">
            <table>
              <thead>
                <tr>
                  {[
                    'Server',
                    'Component',
                    'Injected color',
                    'Since',
                    'Duration',
                    'Action',
                  ].map((h) => (
                    <th key={h}>{h}</th>
                  ))}
                </tr>
              </thead>
              <tbody>
                {active.map((f) => (
                  <tr key={f.serverId + f.component}>
                    <td>{f.serverId}</td>
                    <td>{f.component}</td>
                    <td>
                      <i className="swatch" style={{ background: f.rgb }} />
                      {f.rgb}
                    </td>
                    <td>{clock(f.at)}</td>
                    <td>{duration(now - f.at)}</td>
                    <td>
                      <Button
                        onClick={() => resetFault(f.serverId, f.component)}
                      >
                        Reset
                      </Button>
                    </td>
                  </tr>
                ))}
              </tbody>
            </table>
          </div>
        ) : (
          <Empty>No active faults in this rack.</Empty>
        )}
      </Panel>
      <Panel title="Vision validation" extra={<Badge>{id}</Badge>}>
        <p>
          Injection changes the rack lights. Run an inspection to collect a new
          independent prediction.
        </p>
        <div className="table-wrap">
          <table>
            <thead>
              <tr>
                <th>Component</th>
                <th>Injected state</th>
                <th>Vision prediction</th>
                <th>Comparison</th>
              </tr>
            </thead>
            <tbody>
              {observations.map((r) => {
                const f = faults.find(
                  (e) => e.serverId === id && e.component === r.component,
                )
                const label = f?.fault ? 'Fault' : 'Healthy'
                const result =
                  !history.some(
                    (j) => j.report && chassis(j.target).id === id,
                  ) || r.time < (f?.at ?? 0)
                    ? 'Awaiting inspection'
                    : ['Unknown', 'Not Observed'].includes(r.color)
                      ? 'Inconclusive'
                      : (r.color === 'Red') === !!f?.fault
                        ? 'Match'
                        : 'Mismatch'
                return (
                  <tr key={r.component}>
                    <td>{r.component}</td>
                    <td>{label}</td>
                    <td>{r.color}</td>
                    <td>
                      <Badge tone={result === 'Match' ? 'green' : 'amber'}>
                        {result}
                      </Badge>
                    </td>
                  </tr>
                )
              })}
            </tbody>
          </table>
        </div>
      </Panel>
    </>
  )
}

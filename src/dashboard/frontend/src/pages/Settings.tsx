import { useState } from 'react'
import { Badge, Button, Field, Modal, Panel } from '../components/common'
import { racks, servers } from '../config/targets'
import { configure, freshState, notify, set, usePlant } from '../store'

export default function Settings() {
  const { settings: s, active, pending } = usePlant(),
    [confirm, ask] = useState(false)
  return (
    <>
      <div className="grid-two">
        <Panel title="Operator preferences">
          <Field label="Appearance">
            <select
              value={s.theme}
              onChange={(e) =>
                configure({ theme: e.target.value as typeof s.theme })
              }
            >
              <option>Dark</option>
              <option>Light</option>
            </select>
          </Field>
          <label className="check">
            <input
              type="checkbox"
              checked={s.notifications}
              onChange={(e) => configure({ notifications: e.target.checked })}
            />
            Show action notifications
          </label>
          <Field label="Default rack">
            <select
              value={s.rack}
              onChange={(e) => configure({ rack: +e.target.value })}
            >
              {racks.map((n) => (
                <option key={n}>{n}</option>
              ))}
            </select>
          </Field>
          <Field label="Default server">
            <select
              value={s.server}
              onChange={(e) => configure({ server: +e.target.value })}
            >
              {servers.map((n) => (
                <option key={n}>{n}</option>
              ))}
            </select>
          </Field>
          <small>Default target applies on the next page load.</small>
        </Panel>
        <Panel title="Simulator settings">
          <Field label={`Default inspection distance · ${s.distance} mm`}>
            <input
              type="range"
              min="100"
              max="500"
              value={s.distance}
              onChange={(e) => configure({ distance: +e.target.value })}
            />
          </Field>
          <Field label={`Detection confidence · ${s.confidence}%`}>
            <input
              type="range"
              min="50"
              max="100"
              value={s.confidence}
              onChange={(e) => configure({ confidence: +e.target.value })}
            />
          </Field>
          <Field label="Telemetry update rate">
            <select
              value={s.rate}
              onChange={(e) => configure({ rate: +e.target.value })}
            >
              {[1, 2, 4].map((n) => (
                <option key={n} value={n}>
                  {n} Hz
                </option>
              ))}
            </select>
          </Field>
          <Field label="Simulation speed">
            <select
              value={s.speed}
              onChange={(e) => configure({ speed: +e.target.value })}
            >
              {[0.5, 1, 2, 4].map((n) => (
                <option value={n} key={n}>
                  {n}×
                </option>
              ))}
            </select>
          </Field>
          <small>Applies to mock timelines and the next dashboard MoveIt goal. Higher speeds request faster arm motion and fewer planning attempts. Gazebo’s world clock is unchanged.</small>
        </Panel>
      </div>
      <Panel title="Future integrations" extra={<Badge>INACTIVE</Badge>}>
        <p>
          Address notes are stored locally. Saving them does not connect to a
          server.
        </p>
        <div className="grid-two">
          <Field label="Backend address">
            <input
              placeholder="https://example.invalid"
              value={s.backend}
              onChange={(e) => configure({ backend: e.target.value })}
            />
          </Field>
          <Field label="WebSocket address">
            <input
              placeholder="wss://example.invalid"
              value={s.websocket}
              onChange={(e) => configure({ websocket: e.target.value })}
            />
          </Field>
        </div>
      </Panel>
      <Panel title="Demonstration data">
        <p>
          Restore the initial rack, empty AMR deck, sample history and default
          settings. This is a manual reset of this browser profile only.
        </p>
        <Button
          variant="destructive"
          disabled={!!(active || pending)}
          onClick={() => ask(true)}
        >
          Reset demonstration data
        </Button>
        {(active || pending) && (
          <small>Finish or cancel the active job first.</small>
        )}
      </Panel>
      <Modal
        open={confirm}
        title="Reset local demonstration?"
        description="This removes your mock job history, overrides and recovery state."
        onClose={() => ask(false)}
      >
        <div className="actions">
          <Button onClick={() => ask(false)}>Keep data</Button>
          <Button
            variant="destructive"
            onClick={() => {
              set(freshState())
              ask(false)
              notify('Demonstration data restored')
            }}
          >
            Confirm reset
          </Button>
        </div>
      </Modal>
    </>
  )
}

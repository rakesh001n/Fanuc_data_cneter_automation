import {
  chassis,
  components,
  driveInfo,
  drives,
  pad,
  racks,
  servers,
} from '../config/targets'
import { selectTarget, usePlant } from '../store'
import { Badge, Field, Panel } from './common'

export function Selectors({ drive = false }: { drive?: boolean }) {
  const t = usePlant((s) => s.target)
  return (
    <div className="selectors">
      {(
        ['rack', 'server', ...(drive ? ['drive'] : [])] as (
          | 'rack'
          | 'server'
          | 'drive'
        )[]
      ).map((key) => (
        <Field key={key} label={key === 'drive' ? 'HDD bay' : key}>
          <select
            value={t[key]}
            onChange={(e) => selectTarget({ [key]: Number(e.target.value) })}
          >
            {(key === 'rack' ? racks : key === 'server' ? servers : drives).map(
              (n) => (
                <option value={n} key={n}>
                  {key} {pad(n)}
                </option>
              ),
            )}
          </select>
        </Field>
      ))}
    </div>
  )
}
export function Rack({ placedBays }: { placedBays?: number[] }) {
  const { target, faults, bays } = usePlant()
  return (
    <Panel title="Rack explorer" extra={<Badge>FRONT ELEVATION</Badge>}>
      <div className="rack-buttons">
        {racks.map((n) => (
          <button
            key={n}
            aria-pressed={target.rack === n}
            onClick={() => selectTarget({ rack: n })}
          >
            R{pad(n)}
          </button>
        ))}
      </div>
      <div className="rack-frame">{[...servers].reverse().map(render)}</div>
      <div className="legend">
        <i className="dot green" /> Present <i className="dot yellow" />{' '}
        Selected <i className="dot" /> Empty
      </div>
    </Panel>
  )
  function render(server: number) {
    const t = { ...target, server },
      c = chassis(t)
    return (
      <div
        className={`chassis ${server === target.server ? 'active' : ''}`}
        key={server}
      >
        <button
          className="chassis-label"
          onClick={() => selectTarget({ server })}
        >
          <b>S{pad(server)}</b>
          <span>TAG {c.marker}</span>
          <span className="marker" />
        </button>
        <div className="bay-grid">
          {drives.map((d) => {
            const info = driveInfo({ ...t, drive: d }),
              empty = placedBays ? placedBays.includes(info.marker) : bays[info.marker] === 'PLACED'
            return (
              <button
                key={d}
                className={`${target.drive === d && target.server === server ? 'chosen' : ''} ${empty ? 'vacant' : ''}`}
                title={`Server ${server} · Drive ${d} · marker ${info.marker} · ${empty ? 'empty' : 'present'}`}
                onClick={() => selectTarget({ server, drive: d })}
              >
                <i />
                {empty ? 'EMPTY' : `D${pad(d)}`}
                <em />
              </button>
            )
          })}
        </div>
        <div className="diodes">
          {components.map((k) => {
            const event = faults.find(
              (f) => f.serverId === c.id && f.component === k,
            )
            const ledColor = event?.rgb ?? '#22c55e'
            return (
              <i
                key={k}
                role="img"
                aria-label={`${k} light on server ${server}`}
                title={`${k}: ${event?.fault ? 'fault' : 'healthy'}`}
                style={{
                  backgroundColor: ledColor,
                  boxShadow: `0 0 6px ${ledColor}`,
                }}
              />
            )
          })}
        </div>
      </div>
    )
  }
}

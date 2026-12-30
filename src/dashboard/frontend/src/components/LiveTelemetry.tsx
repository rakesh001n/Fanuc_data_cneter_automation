import { Badge, Empty, Field, KV, Panel } from './common'
import { driveInfo, drives } from '../config/targets'
import { useState } from 'react'

type Sample<T> = { state: 'live' | 'stale'; age: number; capture?: string; value: T | null }
export type Telemetry = {
  bayId: number
  history?: Record<string, number>[]
  streams: {
    bay?: Sample<string>; contact?: Sample<string>; force?: Sample<number>
    task?: Sample<string>; grasp?: Sample<string>; marker?: Sample<number>
    camera?: Sample<string>; joints?: Sample<Record<string, number>>
    velocities?: Sample<Record<string, number>>; tcp?: Sample<number[]>
    rgb?: Sample<string>; depth?: Sample<string>
  }
  events: { source: string; value: string; received: number }[]
}

export function LiveTelemetry({ data, offline, rack, server }: {
  data?: Telemetry; offline: boolean; rack: number; server: number
}) {
  const [drive, setDrive] = useState(1)
  const expected = driveInfo({ rack, server, drive })
  const streams = data?.streams ?? {}
  function freshness(sample?: Sample<unknown>) {
    if (offline) return 'Disconnected'
    return sample ? `${sample.state.toUpperCase()} · ${sample.age}s ago` : 'Waiting'
  }
  function reading(sample?: Sample<string | number>, unit = '') {
    return <>{sample?.state === 'live' && <b>{sample.value == null ? 'Unavailable' : `${sample.value}${unit}`} · </b>}{freshness(sample)}</>
  }
  return <>
    <div className="grid-wide">
      <Panel title="HDD camera" extra={<Badge>{freshness(streams.camera)}</Badge>}>
        {streams.camera?.state === 'live' && streams.camera.value
          ? <img className="camera-image" src={`data:image/jpeg;base64,${streams.camera.value}`} alt="Latest annotated HDD detector frame" />
          : <Empty>No fresh HDD frame.</Empty>}
        <code>/bay/annotated</code>
      </Panel>
      <Panel title="HDD observations">
        <Field label="Drive to look up"><select value={drive} onChange={e => setDrive(Number(e.target.value))}>
          {drives.map(n => <option key={n}>{n}</option>)}
        </select></Field>
        <p>Rack {rack} / server {server} / drive {drive}: expected HDD marker <b>{expected.marker}</b> ({expected.slot}).</p>
        <p>Feedback below comes from the running simulation. Target selection only changes the lookup above.</p>
        <KV pairs={[
          ['Observed HDD marker', reading(streams.marker)],
          ['Monitored simulator bay', data?.bayId ?? 'Unavailable'],
          ['Bay state', reading(streams.bay)], ['Contact', reading(streams.contact)],
          ['Button force', reading(streams.force, ' N')],
          ['Task stage', reading(streams.task)], ['Grasp stage', reading(streams.grasp)],
        ]}/>
      </Panel>
    </div>
    <div className="grid-wide">
      <Panel title="Robot joint positions" extra={<Badge>{freshness(streams.joints)}</Badge>}>
        {streams.joints?.state === 'live' && streams.joints.value
          ? <KV pairs={Object.entries(streams.joints.value).map(([name, pos]) => [name, pos.toFixed(4)])} />
          : <Empty>No current joint feedback.</Empty>}
        <code>/joint_states · radians (rotary) / metres (linear)</code>
      </Panel>
      <Panel title="Observed stage changes">
        <p>Latest first, by bridge receipt time. PLACED indicates release; COMPLETE indicates retreat.</p>
        {data?.events.length ? <ol>{data.events.map((event, i) =>
          <li key={i}><time>{new Date(event.received * 1000).toLocaleTimeString()}</time> · {event.source}: <b>{event.value}</b></li>
        )}</ol> : <Empty>No observed stage changes.</Empty>}
      </Panel>
    </div>
  </>
}

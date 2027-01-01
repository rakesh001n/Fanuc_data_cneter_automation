import { useState } from 'react'
import { CameraImage } from '../components/LiveCamera'
import { Badge, Empty, Field, Panel } from '../components/common'
import { chassis, racks, servers } from '../config/targets'
import { confidenceLabel, topics, useLiveFeed, type CameraSource } from '../services/monitorService'
import { LiveTelemetry } from '../components/LiveTelemetry'
import { LiveHddRemoval } from '../components/LiveHddRemoval'

const targets = racks.flatMap(rack => servers.map(server => chassis({ rack, server })))
const indicators = ['Data', 'Health', 'Memory', 'PCIE', 'Power', 'Status-light-indication', 'Temp']

export default function LiveMonitor() {
  const data = useLiveFeed()
  const [id, select] = useState('rack_3_server_2')
  const [source, setSource] = useState<CameraSource>('rgb')
  const target = targets.find(t => t.id === id)!
  const server = data.state === 'live' ? data.servers?.find(s => s.id === id && s.marker === target.marker) : undefined
  const messages = {
    waiting: 'Waiting for detector reports.',
    disconnected: 'Monitor disconnected. Start the local read-only bridge and check the dashboard proxy.',
    stale: 'Stale report. Current readings and camera evidence are withheld.',
    error: `Detector report error: ${data.detail ?? 'Invalid report'}`,
    live: server ? 'Chassis marker observed in this capture.' : 'Selected chassis marker not observed in this capture.',
  }
  return <main className="live-monitor">
    <div className="page-intro"><div><div className="product-title">Datacenter Maintenance</div><h1>Live monitor</h1><p>Live ROS inspection and robot telemetry, with HDD removal controls for Gazebo.</p></div></div>
    <Panel title="Detector feed" extra={<Badge tone={data.state === 'live' ? 'green' : 'amber'}>{data.state.toUpperCase()}</Badge>}>
      <p role="status">{messages[data.state]}</p>
      <div className="controls"><Field label="Observed target"><select value={id} onChange={e => select(e.target.value)}>{targets.map(t => <option key={t.id}>{t.id}</option>)}</select></Field><span>Expected ArUco {target.marker}</span>
      {data.capture && <code>ROS capture {data.capture} s · {data.frame} · received {data.age}s ago</code>}</div>
    </Panel>
    <div className="grid-wide"><Panel title="Live camera">
      <Field label="Vision feed">
        <select value={source} onChange={e => setSource(e.target.value as CameraSource)}>
          <option value="rgb">Wrist RGB · {topics.rgb}</option>
          <option value="depth">Depth (grayscale) · {topics.depth}</option>
          <option value="status">Status-light annotations · {topics.status}</option>
          <option value="camera">HDD annotations · {topics.camera}</option>
        </select>
      </Field>
      <CameraImage data={data} source={source}/>
    </Panel><Panel title="Observed indicators" extra={<Badge>{server ? `DETECTED ${server.marker}` : 'NO CURRENT TARGET'}</Badge>}>
      {server ? [...new Set([...indicators, ...Object.keys(server.readings)])].map(name => {
        const reading = server.readings[name]
        const color = reading?.[0]
        return <div className="reading" key={name}><b className="grow">{name}</b><span className={color === 'RED' ? 'tone-red' : color === 'GREEN' ? 'tone-green' : 'muted'}>{color === 'GREEN' ? 'Green · Healthy' : color === 'RED' ? 'Red · Fault' : color === 'UNKNOWN' ? 'Unknown' : 'Not observed'}</span>{reading && <code>{confidenceLabel(reading[1])}</code>}</div>
      }) : <Empty>No current readings for {id}.</Empty>}
      <code>/status_lights/detections</code>
    </Panel></div>
    <LiveHddRemoval />
    <LiveTelemetry data={data.telemetry} offline={data.state === 'disconnected'} rack={target.rack} server={target.server}/>
  </main>
}

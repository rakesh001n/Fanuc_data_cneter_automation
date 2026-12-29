import { useEffect, useState } from 'react'
import { Link } from 'react-router-dom'
import { ArrowLeft, Radio } from 'lucide-react'
import { Badge, Empty, Field, Panel } from '../components/common'
import { chassis, racks, servers } from '../config/targets'

type Reading = ['GREEN' | 'RED' | 'UNKNOWN', number]
type Observation = { id: string; marker: number; readings: Record<string, Reading> }
type Snapshot = {
  state: 'waiting' | 'live' | 'error' | 'stale' | 'disconnected'
  detail?: string; capture?: string; frame?: string; age?: number
  servers?: Observation[]; jpeg?: string | null
}

const targets = racks.flatMap(rack => servers.map(server => chassis({ rack, server })))
const indicators = ['Data', 'Health', 'Memory', 'PCIE', 'Power', 'Status-light-indication', 'Temp']

function useLiveFeed() {
  const [data, setData] = useState<Snapshot>({ state: 'waiting' })
  useEffect(() => {
    let stopped = false
    let timer: ReturnType<typeof setTimeout>
    let request: AbortController
    async function refresh() {
      request = new AbortController()
      const deadline = setTimeout(() => request.abort(), 3000)
      try {
        const response = await fetch('/monitor-api/status', { cache: 'no-store', signal: request.signal })
        if (!response.ok) throw Error('Monitor unavailable')
        const snapshot: Snapshot = await response.json()
        if (!['waiting', 'live', 'error', 'stale'].includes(snapshot.state))
          throw Error('Unexpected monitor response')
        if (!stopped) setData(snapshot)
      } catch {
        if (!stopped) setData({ state: 'disconnected' })
      } finally {
        clearTimeout(deadline)
        if (!stopped) timer = setTimeout(refresh, 1000)
      }
    }
    void refresh()
    return () => { stopped = true; clearTimeout(timer); request?.abort() }
  }, [])
  return data
}

export default function LiveMonitor() {
  const data = useLiveFeed()
  const [id, select] = useState('rack_3_server_2')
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
    <div className="row between"><Link to="/" className="link-chip"><ArrowLeft size={15}/>Mock dashboard</Link><Badge tone="blue">READ ONLY · ROS 2</Badge></div>
    <div className="page-intro"><div><div className="product-title">Datacenter Maintenance Control</div><h1>Live detector monitor</h1><p>Observations from the running detector. Robot tasks are started outside this dashboard.</p></div></div>
    <Panel title="Detector feed" extra={<Badge tone={data.state === 'live' ? 'green' : 'amber'}>{data.state.toUpperCase()}</Badge>}>
      <p role="status">{messages[data.state]}</p>
      <div className="controls"><Field label="Observed target"><select value={id} onChange={e => select(e.target.value)}>{targets.map(t => <option key={t.id}>{t.id}</option>)}</select></Field><span>Expected ArUco {target.marker}</span>
      {data.capture && <code>ROS capture {data.capture} s · {data.frame} · received {data.age}s ago</code>}</div>
    </Panel>
    <div className="grid-wide"><Panel title="Annotated wrist image" extra={<Radio size={16}/>}>
      {data.state === 'live' && data.jpeg ? <img className="camera-image" src={`data:image/jpeg;base64,${data.jpeg}`} alt={`Annotated detector frame at ROS time ${data.capture}`}/> :
        <Empty>No fresh capture-matched image.</Empty>}
      <code>/status_lights/annotated</code>
    </Panel><Panel title="Observed indicators" extra={<Badge>{server ? `DETECTED ${server.marker}` : 'NO CURRENT TARGET'}</Badge>}>
      {server ? [...new Set([...indicators, ...Object.keys(server.readings)])].map(name => {
        const reading = server.readings[name]
        const color = reading?.[0]
        return <div className="reading" key={name}><b className="grow">{name}</b><span className={color === 'RED' ? 'tone-red' : color === 'GREEN' ? 'tone-green' : 'muted'}>{color === 'GREEN' ? 'Green · Healthy' : color === 'RED' ? 'Red · Fault' : color === 'UNKNOWN' ? 'Unknown' : 'Not observed'}</span>{reading && <code>{Math.round(reading[1] * 100)}%</code>}</div>
      }) : <Empty>No current readings for {id}.</Empty>}
      <code>/status_lights/detections</code>
    </Panel></div>
  </main>
}

import { useState } from 'react'
import { Badge, Empty, Field, Panel } from './common'
import { cameraFrame, topics, type CameraSource, type Snapshot } from '../services/monitorService'

export function CameraImage({ data, source }: { data: Snapshot; source: CameraSource }) {
  return <CameraFrameImage frame={cameraFrame(data, source)} source={source}/>
}

export function CameraFrameImage({ frame, source }: { frame: ReturnType<typeof cameraFrame>; source: CameraSource }) {
  const { url, state, capture } = frame
  return <>
    {url ? <img className="camera-image" style={{aspectRatio: 'auto'}} src={url} alt={`ROS camera ${topics[source]}`} /> :
      <Empty>{state.toUpperCase()} · No current image.</Empty>}
    <code>{topics[source]}{capture && ` · ROS ${capture} s`}</code>
  </>
}

export function WristCamera({ target, data }: { target: {id: string; marker: number}; data: Snapshot }) {
  const [source, select] = useState<'rgb' | 'status'>('rgb')
  const observed = data.state === 'live' && data.servers?.some(s => s.id === target.id && s.marker === target.marker)
  return <Panel title="Wrist camera" extra={<Badge>ROS · READ ONLY</Badge>}>
    <Field label="Wrist feed"><select value={source} onChange={e => select(e.target.value as typeof source)}>
      <option value="rgb">Original RGB</option><option value="status">Status-light annotations</option>
    </select></Field>
    <CameraImage data={data} source={source}/>
    <p>{target.id} · {observed ? `Marker ${target.marker} observed in detector capture ${data.capture}` : 'No current marker observation'}</p>
  </Panel>
}

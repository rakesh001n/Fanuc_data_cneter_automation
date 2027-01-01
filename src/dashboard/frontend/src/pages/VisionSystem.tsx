import { useState } from 'react'
import { CameraImage } from '../components/LiveCamera'
import { Badge, Button, Empty, Field, Panel } from '../components/common'
import { chassis, racks, servers } from '../config/targets'
import { cameraFrame, confidenceLabel, useLiveFeed } from '../services/monitorService'
import { set, usePlant } from '../store'
import { json } from '../utils/files'

const targets = racks.flatMap(rack => servers.map(server => chassis({rack, server})))

export default function VisionSystem() {
  const data = useLiveFeed()
  const session = usePlant(s => s.session)
  const [model, select] = useState<'status' | 'camera'>('status')
  const [scope, setScope] = useState('all')
  const [confidence, setConfidence] = useState(0)
  const observed = data.state === 'live' ? (data.servers ?? []).filter(s =>
    targets.some(t => t.id === s.id && t.marker === s.marker)) : []
  const selected = observed.filter(s => scope === 'all' || s.id === scope)
  const regions = selected.flatMap(s => (s.regions ?? []).map(region =>
    ({...region, server: s.id, marker: s.marker})))
  const rows = regions.filter(r => r.confidence === null || r.confidence * 100 >= confidence)
  function emptyReason() {
    if (data.state !== 'live') return `Status detector: ${data.state}. ${data.detail ?? 'No current report.'}`
    if (!observed.length) return 'No recognized chassis marker in this report.'
    if (!selected.length) return `${scope} was not reported. Reported: ${observed.map(s => s.id).join(', ')}.`
    if (!regions.length) return 'Chassis observed, but no indicator boxes were reported.'
    return `All ${regions.length} indicator boxes are below the ${confidence}% confidence filter.`
  }
  const [width, height] = [data.width ?? 0, data.height ?? 0]
  const crops = rows.filter(({ bbox: [x, y, right, bottom] }) =>
    x >= 0 && y >= 0 && x < right && y < bottom && right <= width && bottom <= height)
  function save(source: 'rgb' | typeof model) {
    const {url, capture} = cameraFrame(data, source)
    if (!url) return
    const link = document.createElement('a')
    link.href = url
    link.download = `${session || 'vision'}-${source}-${capture ?? 'frame'}.jpg`
    link.click()
  }
  return <>
    <Panel title="Camera sources" extra={<Badge>ROS · READ ONLY</Badge>}>
      <div className="controls">
        <Field label="Annotation source"><select value={model} onChange={e => select(e.target.value as typeof model)}>
          <option value="status">Status Lights RF-DETR</option><option value="camera">HDD RF-DETR</option>
        </select></Field>
        <Field label="Status detector chassis"><select value={scope} onChange={e => setScope(e.target.value)}>
          <option value="all">All reported chassis</option>
          {targets.map(t => <option key={t.id} value={t.id}>{t.id} · marker {t.marker}</option>)}
        </select></Field>
        <Field label={`Indicator confidence filter · ${confidence}%`}>
          <input type="range" min="0" max="100" value={confidence}
            onChange={e => setConfidence(Number(e.target.value))}/>
        </Field>
      </div>
    </Panel>
    <div className="grid-three">
      <Panel title="Original RGB"><CameraImage data={data} source="rgb"/></Panel>
      <Panel title="Annotated image"><CameraImage data={data} source={model}/></Panel>
      <Panel title="Depth image"><CameraImage data={data} source="depth"/>
        <p>Near (0.05 m) is white; far (3 m) is dark. Black means no valid depth.</p>
      </Panel>
    </div>
    <Panel title="Indicator regions of interest" extra={<Badge>{scope === 'all' ? 'All reported chassis' : scope}</Badge>}>
      <p>Status detector · {data.state.toUpperCase()}{data.capture && ` · ROS ${data.capture} s`}.
        Crops use the original RGB frame that matches this report.</p>
      {data.matchedRgb && crops.length ? <div className="roi-grid">
        {crops.map(({server, component, bbox: [x, y, right, bottom], color, confidence}, i) =>
          <figure key={i}>
            <svg role="img" aria-label={`${component} indicator crop`}
              viewBox={`${x} ${y} ${right - x} ${bottom - y}`} preserveAspectRatio="xMidYMid slice"
              style={{
                width: `${right - x}px`,
                height: `${bottom - y}px`,
                maxWidth: '100%',
                display: 'block',
                imageRendering: 'auto',
              }}>
              <image width={width} height={height} href={`data:image/jpeg;base64,${data.matchedRgb}`}/>
            </svg>
            <figcaption>{server} · {component} · {color} · {confidenceLabel(confidence)}</figcaption>
          </figure>)}
      </div> : <Empty>{!rows.length ? emptyReason() : !data.matchedRgb
        ? 'Detections available; waiting for the matching RGB frame.'
        : 'No reported boxes fit the image dimensions.'}</Empty>}
    </Panel>
    <Panel title="Status detection stream">
      {rows.length ? <div className="table-wrap"><table>
         <thead><tr><th>Chassis</th><th>Component</th><th>Confidence</th><th>Box [left, top, right, bottom]</th><th>Observed color</th></tr></thead>
         <tbody>{rows.map((r, i) => <tr key={i}><td>{r.server} · {r.marker}</td><td>{r.component}</td><td>{confidenceLabel(r.confidence)}</td><td>{r.bbox.join(', ')}</td><td>{r.color}</td></tr>)}</tbody>
       </table></div> : <Empty>{emptyReason()}</Empty>}
    </Panel>
    <Panel title="Dataset collection">
      <div className="controls">
        <Field label="Session name"><input value={session} onChange={e => set({session: e.target.value})}/></Field>
        <Button disabled={!cameraFrame(data, 'rgb').url} onClick={() => save('rgb')}>Capture current frame</Button>
        <Button disabled={!cameraFrame(data, model).url} onClick={() => save(model)}>Save annotated image</Button>
        <Button disabled={!selected.length} onClick={() => json(session || 'detections', {
          server: selected.length === 1 ? selected[0].id : null, marker: selected.length === 1 ? selected[0].marker : null,
          capture: data.capture, frame: data.frame, width, height, detections: rows,
        })}>Export detection JSON</Button>
      </div>
    </Panel>
  </>
}

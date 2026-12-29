import { useState } from 'react'
import { CaptureButton, Evidence } from '../components/Camera'
import { Badge, Button, Field, Panel, useClock } from '../components/common'
import { components } from '../config/targets'
import { detections, frame, readingsFor } from '../services/visionService'
import { configure, set, usePlant } from '../store'
import { json } from '../utils/files'

export default function VisionSystem() {
  const { target, settings, session, captures } = usePlant()
  const now = useClock()
  const [model, pick] = useState<'HDD Detection' | 'Status Detection'>(
      'Status Detection',
    ),
    [boxes, box] = useState(true),
    [tags, tag] = useState(true),
    [hsv, color] = useState(true)
  const rows = detections(target, model).filter(
    (d) => d.confidence >= settings.confidence,
  )
  const readings = readingsFor(target)
  return (
    <>
      <Panel title="Inference controls">
        <div className="controls">
          <Field label="Active model">
            <select
              value={model}
              onChange={(e) => pick(e.target.value as typeof model)}
            >
              <option value="HDD Detection">HDD RF-DETR</option>
              <option value="Status Detection">Status Lights RF-DETR</option>
            </select>
          </Field>
          <Field label={`Confidence threshold · ${settings.confidence}%`}>
            <input
              type="range"
              min="50"
              max="100"
              value={settings.confidence}
              onChange={(e) =>
                configure({ confidence: Number(e.target.value) })
              }
            />
          </Field>
          {[
            ['Bounding boxes', boxes, box],
            ['ArUco IDs', tags, tag],
            ['HSV results', hsv, color],
          ].map(([l, v, fn]) => (
            <label className="check" key={String(l)}>
              <input
                type="checkbox"
                checked={v as boolean}
                onChange={(e) => (fn as (v: boolean) => void)(e.target.checked)}
              />
              {String(l)}
            </label>
          ))}
        </div>
      </Panel>
      <div className="grid-three">
        {(['RGB Camera', model, 'Depth Camera'] as const).map((m, i) => (
          <Panel
            title={['Original RGB', 'Annotated image', 'Depth image'][i]}
            key={i}
          >
            <div id={['original-frame', 'annotated-frame', 'depth-frame'][i]}>
              <Evidence
                f={{
                  ...frame(target, m, i === 1 && boxes, i === 1 && tags),
                  timestamp: now,
                  detections: rows,
                }}
              />
            </div>
          </Panel>
        ))}
      </div>
      <div className="grid-two">
        {(['HDD Detection', 'Status Detection'] as const).map((m, i) => (
          <Panel
            key={m}
            title={i ? 'Status Lights RF-DETR' : 'HDD RF-DETR'}
            extra={
              <Badge tone={model === m ? 'green' : ''}>
                {model === m ? 'ACTIVE' : 'STANDBY'}
              </Badge>
            }
          >
            <div className="camera-meta">
              <code>{i ? '24' : '31'} ms</code>
              <span>{i ? '30' : '24'} FPS</span>
              <span>1280 × 720</span>
              <span>{model === m ? rows.length : 0} detections</span>
            </div>
          </Panel>
        ))}
      </div>
      <Panel title="Detection stream">
        <div className="table-wrap">
          <table>
            <thead>
              <tr>
                {[
                  'Class',
                  'Confidence',
                  'Box [x,y,w,h]',
                  'Center px',
                  'Server ID',
                  'ArUco',
                  'Color',
                ].map((k) => (
                  <th key={k}>{k}</th>
                ))}
              </tr>
            </thead>
            <tbody>
              {rows.map((d) => (
                <tr key={d.label}>
                  <td>{d.label}</td>
                  <td>{d.confidence}%</td>
                  <td>{d.box.join(', ')}</td>
                  <td>
                    {Math.round(d.box[0] + d.box[2] / 2)},{' '}
                    {Math.round(d.box[1] + d.box[3] / 2)}
                  </td>
                  <td>{d.serverId}</td>
                  <td>{d.marker}</td>
                  <td>{hsv ? d.color : 'Hidden'}</td>
                </tr>
              ))}
            </tbody>
          </table>
          {!rows.length && <p>No detections above the threshold.</p>}
        </div>
      </Panel>
      {hsv && (
        <Panel title="Indicator regions of interest">
          <div className="roi-grid">
            {components.map((c, i) => {
              const reading = readings[i]
              return (
                <div key={c}>
                  <div
                    className="roi"
                    style={{ backgroundPosition: `${8 + 16 * i}% 60%` }}
                  />
                  <b>{c}</b>
                  <small>
                    {reading.color === 'Red'
                      ? 'R 87% / G 3%'
                      : reading.color === 'Green'
                        ? 'R 2% / G 85%'
                        : 'R — / G —'}
                  </small>
                </div>
              )
            })}
          </div>
        </Panel>
      )}
      <Panel
        title="Dataset collection"
        extra={<Badge>{captures} CAPTURES</Badge>}
      >
        <div className="controls">
          <Field label="Session name">
            <input
              value={session}
              onChange={(e) => set({ session: e.target.value })}
            />
          </Field>
          <CaptureButton id="original-frame" label="Capture current frame" />
          <CaptureButton id="annotated-frame" label="Save annotated image" />
          <Button
            onClick={() =>
              json(session || 'detections', {
                session,
                timestamp: now,
                detections: rows,
              })
            }
          >
            Export detection JSON
          </Button>
        </div>
      </Panel>
    </>
  )
}

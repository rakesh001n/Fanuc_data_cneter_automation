import { useEffect, useRef, useState } from 'react'
import {
  Aperture,
  Camera as CameraIcon,
  Crosshair,
  Expand,
  Pause,
  Play,
  ScanLine,
  SquareDashed,
} from 'lucide-react'
import { frame } from '../services/visionService'
import { notify, set, usePlant } from '../store'
import type { CameraFrame, CameraMode } from '../types'
import { chassis, pad } from '../config/targets'
import { clock, download } from '../utils/files'
import { Badge, Button, Panel, useClock } from './common'

export const modes: CameraMode[] = [
  'RGB Camera',
  'Depth Camera',
  'HDD Detection',
  'Status Detection',
]
export function Evidence({ f }: { f: CameraFrame }) {
  const { rack, server } = f.target
  const depth = f.mode === 'Depth Camera'
  return (
    <svg
      viewBox="0 0 800 450"
      className="camera-image"
      role="img"
      aria-label={`${f.mode} simulation evidence for rack ${rack} server ${server}`}
      xmlns="http://www.w3.org/2000/svg"
    >
      <rect width="800" height="450" fill={depth ? '#0b2241' : '#101a23'} />
      <g opacity=".24">
        {[0, 1, 2, 3, 4, 5, 6, 7].map((i) => (
          <path
            key={i}
            d={`M0 ${i * 64}h800 M${i * 115} 0v450`}
            stroke="#4e6a7b"
            fill="none"
          />
        ))}
      </g>
      <image
        href="/server-panel.jpg"
        x="0"
        y="95"
        width="800"
        height="200"
        style={{
          filter: depth
            ? 'grayscale(1) sepia(1) hue-rotate(155deg) saturate(5)'
            : undefined,
        }}
      />
      <g stroke="#bacad6" opacity=".55" fill="none">
        <path d="M26 62V42h20 M754 42h20v20 M26 388v20h20 M754 408h20v-20 M388 225h24 M400 213v24" />
      </g>
      {f.boxes &&
        f.detections.map((d) => (
          <g key={d.label}>
            <rect
              x={d.box[0]}
              y={d.box[1]}
              width={d.box[2]}
              height={d.box[3]}
              fill="none"
              stroke={d.color === 'Red' ? '#ff6565' : '#64dbad'}
              strokeWidth="2"
            />
            <text
              x={d.box[0]}
              y={d.box[1] - 4}
              fill="#a8ffdf"
              fontSize="10"
              fontFamily="monospace"
            >
              {d.label}
            </text>
          </g>
        ))}
      {f.tags && (
        <g transform="translate(638 230)">
          <rect width="32" height="32" fill="white" />
          <path fill="black" d="M3 3h26v26H3z" />
          <path
            fill="white"
            d="M7 7h8v4H7zM19 7h6v11h-6zM8 16h6v9H8zM16 21h5v4h-5z"
          />
          <rect y="34" width="82" height="20" fill="#ffd400" />
          <text x="5" y="48" fontSize="12" fontFamily="monospace" fill="#111">
            TAG {chassis(f.target).marker}
          </text>
        </g>
      )}
      <g fill="#afc1ce" fontFamily="monospace" fontSize="13">
        <text x="28" y="26">
          CAM 01 / WRIST RGB-D
        </text>
        <text x="595" y="26">
          SIMULATED FRAME
        </text>
        <text x="28" y="435">
          R{pad(rack)} · S{pad(server)} / {f.mode.toUpperCase()}
        </text>
        <text x="702" y="435">
          {clock(f.timestamp)}
        </text>
      </g>
    </svg>
  )
}
export async function capture(svg: SVGSVGElement, name: string) {
  const clone = svg.cloneNode(true) as SVGSVGElement
  const image = clone.querySelector('image')
  if (image) {
    const response = await fetch('/server-panel.jpg')
    if (!response.ok) throw Error('Image unavailable')
    const blob = await response.blob()
    const data = await new Promise<string>((resolve, reject) => {
      const r = new FileReader()
      r.onload = () => resolve(String(r.result))
      r.onerror = reject
      r.readAsDataURL(blob)
    })
    image.setAttribute('href', data)
  }
  download(
    `${name}.svg`,
    new XMLSerializer().serializeToString(clone),
    'image/svg+xml',
  )
  set((s) => ({ captures: s.captures + 1 }))
  notify('Frame downloaded')
}
export function CameraViewer() {
  const target = usePlant((s) => s.target),
    readings = usePlant((s) => s.readings)
  const session = usePlant((s) => s.session)
  const [mode, modeSet] = useState<CameraMode>('RGB Camera'),
    [boxes, boxSet] = useState(false),
    [tags, tagSet] = useState(true)
  const [paused, pause] = useState<CameraFrame | null>(null)
  const host = useRef<HTMLDivElement>(null)
  const now = useClock()
  useEffect(() => {
    pause(null)
  }, [target, mode])
  const live = paused ?? {
    ...frame(target, mode, boxes, tags, readings[chassis(target).id]),
    timestamp: now,
  }
  const display = { ...live, boxes, tags }
  return (
    <Panel
      title="Wrist camera"
      className="camera-panel"
      extra={
        <Badge tone={paused ? 'amber' : 'green'}>
          {paused ? 'PAUSED' : 'SIM FEED'}
        </Badge>
      }
    >
      <div className="tabs">
        {modes.map((m) => (
          <button
            key={m}
            className={mode === m ? 'selected' : ''}
            onClick={() => {
              modeSet(m)
              boxSet(m.endsWith('Detection'))
            }}
          >
            {m}
          </button>
        ))}
      </div>
      <div className="viewer" ref={host}>
        <Evidence f={display} />
        <div className="tools">
          <button
            title="Fullscreen"
            aria-label="Fullscreen"
            onClick={() =>
              host.current
                ?.requestFullscreen()
                .catch(() => notify('Fullscreen unavailable'))
            }
          >
            <Expand />
          </button>
          <button
            title="Capture image"
            aria-label="Capture image"
            onClick={() => {
              const svg = host.current?.querySelector('svg')
              if (svg)
                void capture(svg, session).catch(() => notify('Capture failed'))
            }}
          >
            <CameraIcon />
          </button>
          <button
            aria-pressed={boxes}
            title="Toggle bounding boxes"
            aria-label="Toggle bounding boxes"
            onClick={() => boxSet(!boxes)}
          >
            <SquareDashed />
          </button>
          <button
            aria-pressed={tags}
            title="Toggle ArUco IDs"
            aria-label="Toggle ArUco IDs"
            onClick={() => tagSet(!tags)}
          >
            <Crosshair />
          </button>
          <button
            title="Pause or resume feed"
            aria-label="Pause or resume feed"
            onClick={() => pause(paused ? null : live)}
          >
            {paused ? <Play /> : <Pause />}
          </button>
        </div>
      </div>
      <div className="camera-meta">
        <span>
          <Aperture />
          1280 × 720
        </span>
        <span>30 FPS</span>
        <span>
          <ScanLine />
          24 ms
        </span>
        <code>wrist_camera_optical</code>
      </div>
    </Panel>
  )
}
export function CaptureButton({ id, label }: { id: string; label: string }) {
  return (
    <Button
      onClick={() => {
        const svg = document.querySelector<SVGSVGElement>(`#${id} svg`)
        if (svg) void capture(svg, id).catch(() => notify('Capture failed'))
      }}
    >
      <CameraIcon size={14} />
      {label}
    </Button>
  )
}

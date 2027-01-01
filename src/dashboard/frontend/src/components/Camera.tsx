import { useRef, useState } from 'react'
import { Camera as CameraIcon, Expand, Pause, Play } from 'lucide-react'
import { cameraFrame, useLiveFeed, type CameraSource } from '../services/monitorService'
import { notify, set, usePlant } from '../store'
import { Badge, Panel } from './common'
import { CameraFrameImage } from './LiveCamera'

const modes = {
  rgb: 'RGB Camera',
  depth: 'Depth Camera',
  camera: 'HDD Detection',
  status: 'Status Detection',
} satisfies Record<CameraSource, string>
const sources = Object.keys(modes) as CameraSource[]

export function CameraViewer() {
  const data = useLiveFeed()
  const session = usePlant((state) => state.session)
  const [source, setSource] = useState<CameraSource>('rgb')
  const [paused, setPaused] = useState<ReturnType<typeof cameraFrame> | null>(null)
  const host = useRef<HTMLDivElement>(null)
  const current = cameraFrame(data, source)
  const display = paused ?? current

  function capture() {
    if (!display.url) return
    const link = document.createElement('a')
    link.href = display.url
    link.download = `${session || 'wrist'}-${source}-${display.capture ?? 'frame'}.jpg`
    link.click()
    set((state) => ({ captures: state.captures + 1 }))
    notify('Frame downloaded')
  }

  return (
    <Panel title="Wrist camera" className="camera-panel"
      extra={<Badge tone={display.url && !paused ? 'green' : 'amber'}>
        {paused ? 'PAUSED' : display.state.toUpperCase()}
      </Badge>}>
      <div className="tabs">
        {sources.map((mode) => (
          <button key={mode} className={source === mode ? 'selected' : ''}
            aria-pressed={source === mode}
            onClick={() => {
              setSource(mode)
              setPaused(null)
            }}>
            {modes[mode]}
          </button>
        ))}
      </div>
      <div className="viewer" ref={host}>
        <CameraFrameImage frame={display} source={source} />
        <div className="tools">
          <button title="Fullscreen" aria-label="Fullscreen"
            onClick={() => host.current?.requestFullscreen().catch(() => notify('Fullscreen unavailable'))}>
            <Expand />
          </button>
          <button title="Capture image" aria-label="Capture image" disabled={!display.url} onClick={capture}>
            <CameraIcon />
          </button>
          <button title="Pause or resume feed" aria-label={paused ? 'Resume feed' : 'Pause feed'}
            disabled={!display.url} onClick={() => setPaused(paused ? null : current)}>
            {paused ? <Play /> : <Pause />}
          </button>
        </div>
      </div>
    </Panel>
  )
}

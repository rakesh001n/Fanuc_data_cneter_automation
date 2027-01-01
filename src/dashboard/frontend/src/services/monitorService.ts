import { useEffect, useState } from 'react'
import type { Telemetry } from '../components/LiveTelemetry'

type Color = 'GREEN' | 'RED' | 'UNKNOWN'
export type Region = { component: string; color: Color; confidence: number | null; bbox: [number, number, number, number] }
type Observation = { id: string; marker: number; readings: Record<string, [Color, number | null]>; regions?: Region[] }
export type Snapshot = {
  state: 'waiting' | 'live' | 'error' | 'stale' | 'disconnected'
  detail?: string; capture?: string; frame?: string; age?: number
  width?: number; height?: number; servers?: Observation[]; jpeg?: string | null
  matchedRgb?: string; telemetry?: Telemetry
}

export const confidenceLabel = (score: number | null) =>
  score === null ? 'Calibrated ROI' : `${Math.round(score * 100)}%`

export function useLiveFeed(feed: 'status' | 'robot' = 'status') {
  const [data, setData] = useState<Snapshot>({ state: 'waiting' })
  useEffect(() => {
    let stopped = false
    let timer: ReturnType<typeof setTimeout>
    let request: AbortController
    async function refresh() {
      request = new AbortController()
      const deadline = setTimeout(() => request.abort(), 3000)
      try {
        const response = await fetch(`/monitor-api/${feed}`, { cache: 'no-store', signal: request.signal })
        if (!response.ok) throw Error('Monitor unavailable')
        const snapshot: Snapshot = await response.json()
        if (!['waiting', 'live', 'error', 'stale'].includes(snapshot.state))
          throw Error('Unexpected monitor response')
        if (!stopped) setData(snapshot)
      } catch {
        if (!stopped) setData({ state: 'disconnected' })
      } finally {
        clearTimeout(deadline)
        if (!stopped) timer = setTimeout(refresh, feed === 'robot' ? 200 : 1000)
      }
    }
    void refresh()
    return () => { stopped = true; clearTimeout(timer); request?.abort() }
  }, [feed])
  return data
}

export type CameraSource = 'rgb' | 'status' | 'camera' | 'depth'
export const topics = {
  rgb: '/bay/image_raw', status: '/status_lights/annotated',
  camera: '/bay/annotated', depth: '/bay/depth/image_raw',
}

export function cameraFrame(data: Snapshot, source: CameraSource) {
  const sample = source === 'status'
    ? { state: data.state, capture: data.capture, value: data.jpeg }
    : data.telemetry?.streams[source]
  const url = sample?.state === 'live' && sample.value ? `data:image/jpeg;base64,${sample.value}` : null
  const state = data.state === 'disconnected' ? 'disconnected' : sample?.state ?? 'waiting'
  return { url, state: state === 'live' && !url ? 'waiting for image' : state, capture: sample?.capture }
}

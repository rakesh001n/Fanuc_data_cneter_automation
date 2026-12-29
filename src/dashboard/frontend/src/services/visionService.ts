import { chassis, components, driveInfo } from '../config/targets'
import { get } from '../store'
import type {
  CameraFrame,
  CameraMode,
  Detection,
  Indicator,
  InspectionResult,
  Scenario,
  Target,
} from '../types'

export function readingsFor(t: Target): Indicator[] {
  return (
    get().readings[chassis(t).id] ??
    components.map((component) => ({
      component,
      color: 'Not Observed',
      confidence: null,
      time: 0,
    }))
  )
}
export function detections(
  t: Target,
  mode: CameraMode,
  readings = readingsFor(t),
): Detection[] {
  const { id, marker } = chassis(t)
  if (mode === 'HDD Detection') {
    return Array.from(
      { length: 6 },
      (_, i): Detection => ({
        label: `HDD ${i + 1}`,
        confidence: 99 - i,
        box: [83 + (i % 3) * 111, 164 + Math.floor(i / 3) * 29, 106, 26],
        color: 'Unknown',
        marker: driveInfo({ ...t, drive: i + 1 }).marker,
        serverId: id,
      }),
    ).filter(
      (_, i) =>
        !(
          get().bay === 'PLACED' && driveInfo({ ...t, drive: i + 1 }).configured
        ),
    )
  }
  return readings
    .filter((r) => r.color !== 'Not Observed')
    .map((r) => {
      const n = components.indexOf(r.component)
      return {
        label: r.component,
        confidence: r.confidence ?? 0,
        box: [80 + n * 98, 168, 22, 26],
        color: r.color,
        marker,
        serverId: id,
      }
    })
}
export function frame(
  t: Target,
  mode: CameraMode,
  boxes: boolean,
  tags: boolean,
  readings = readingsFor(t),
): CameraFrame {
  return {
    target: { ...t },
    timestamp: Date.now(),
    mode,
    boxes,
    tags,
    detections: detections(t, mode, readings),
  }
}
export function inspect(
  t: Target,
  scenario: Scenario,
  threshold: number,
): InspectionResult {
  const id = chassis(t).id
  const readings = components.map((component, i): Indicator => {
    const injected = get().faults.find(
      (f) => f.serverId === id && f.component === component,
    )
    const rgb = injected?.rgb ?? '#22c55e'
    const [r, g] = [
      parseInt(rgb.slice(1, 3), 16),
      parseInt(rgb.slice(3, 5), 16),
    ]
    const b = parseInt(rgb.slice(5), 16)
    let color: Indicator['color'] =
      r > Math.max(g, b) * 1.25
        ? 'Red'
        : g > Math.max(r, b) * 1.25
          ? 'Green'
          : 'Unknown'
    if (scenario === 'False positive' && component === 'Memory') color = 'Red'
    if (scenario === 'False negative' && injected?.fault) color = 'Green'
    if (scenario === 'Unknown color' && component === 'Memory')
      color = 'Unknown'
    const confidence = [99, 96, 98, 95, 97, 98][i]
    if (
      scenario === 'Missing marker' ||
      scenario === 'Stale report' ||
      (scenario === 'Occluded indicator' && i === 4) ||
      confidence < threshold
    )
      color = 'Not Observed'
    return {
      component,
      color,
      confidence: color === 'Not Observed' ? null : confidence,
      time: Date.now(),
    }
  })
  const faults = readings
    .filter((r) => r.color === 'Red')
    .map((r) => r.component)
  const uncertain = readings.some((r) =>
    ['Unknown', 'Not Observed'].includes(r.color),
  )
  return {
    readings,
    faults,
    health: uncertain
      ? 'Inconclusive'
      : faults.length
        ? 'Fault detected'
        : 'Healthy',
    frame: frame(
      t,
      'Status Detection',
      true,
      scenario !== 'Missing marker',
      readings,
    ),
  }
}

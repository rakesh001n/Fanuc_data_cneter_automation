import { chassis, components } from '../config/targets'
import { get } from '../store'
import type {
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
  }
}

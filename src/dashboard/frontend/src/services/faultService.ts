import { chassis } from '../config/targets'
import { notify, set } from '../store'
import type { ComponentName, Target } from '../types'

export function inject(
  t: Target,
  component: ComponentName,
  fault: boolean,
  rgb: string,
) {
  const serverId = chassis(t).id
  set((s) => ({
    faults: [
      ...s.faults.filter(
        (f) => f.serverId !== serverId || f.component !== component,
      ),
      { serverId, component, fault, rgb, at: Date.now() },
    ],
  }))
  notify(`${component} simulation updated on ${serverId}`)
}
export function resetFault(serverId?: string, component?: ComponentName) {
  set((s) => ({
    faults: s.faults.filter(
      (f) =>
        serverId &&
        (f.serverId !== serverId || (component && f.component !== component)),
    ),
  }))
  notify('Selected indicator overrides cleared')
}

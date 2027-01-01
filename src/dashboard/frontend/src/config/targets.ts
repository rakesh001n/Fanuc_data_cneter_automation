import type { ComponentName, Server, Target } from '../types'

// Default rack in maintenance_scene; inspection target in maintenance_automation.
export const initialTarget: Target = { rack: 3, server: 2, drive: 1 }
export const racks = [initialTarget.rack]
// Rack 3 contains four server chassis; keep the maintenance target (server 2)
// selected by default while allowing the rack explorer to show/select all four.
export const servers = [1, 2, 3, 4]
export const drives = [1, 2, 3, 4, 5, 6]
export const components: ComponentName[] = [
  'Data',
  'Temperature',
  'Power',
  'PCIe',
  'Memory',
  'Overall Status',
]
export const pad = (n: number) => String(n).padStart(2, '0')
export function chassis(t: Pick<Target, 'rack' | 'server'>): Server {
  return {
    rack: t.rack,
    server: t.server,
    id: `rack_${t.rack}_server_${t.server}`,
    marker: 200 + (t.rack - 1) * 4 + t.server - 1,
  }
}
export function driveInfo(t: Target) {
  const offset = (t.server - 1) * 6 + t.drive - 1
  return {
    marker:
      t.rack === 3
        ? 23 - offset
        : 24 + [1, 2, 4, 5].indexOf(t.rack) * 24 + offset,
    slot: `${t.server === 1 ? 'rack' : `slot_${pad(t.server - 1)}`}_bay_${t.drive}`,
    configured: racks.includes(t.rack) && servers.includes(t.server) && drives.includes(t.drive),
  }
}
export const location = (t: Target) =>
  `Rack ${pad(t.rack)} / Server ${pad(t.server)}`

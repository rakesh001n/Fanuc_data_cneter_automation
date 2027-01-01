import { create } from 'zustand'
import { persist } from 'zustand/middleware'
import { driveInfo, initialTarget } from '../config/targets'
import { baseline, initialHistory, settings } from '../mocks/data'
import type {
  BayState,
  FaultEvent,
  Indicator,
  MaintenanceJob,
  Settings,
  Target,
} from '../types'

type State = {
  target: Target
  settings: Settings
  active: MaintenanceJob | null
  pending: MaintenanceJob | null
  history: MaintenanceJob[]
  faults: FaultEvent[]
  readings: Record<string, Indicator[]>
  bays: Record<number, BayState>
  hddInstance: string | null
  recovery: boolean
  commands: string[]
  captures: number
  session: string
  events: { at: number; text: string }[]
  toast: { id: number; text: string } | null
}
export function freshState(): State {
  const now = Date.now()
  return {
    target: { ...initialTarget },
    settings: { ...settings },
    active: null,
    pending: null,
    history: initialHistory(),
    faults: [],
    readings: { rack_3_server_2: baseline(now) },
    bays: {},
    hddInstance: null,
    recovery: false,
    commands: [],
    captures: 0,
    session: 'rack-survey-01',
    events: [
      { at: now, text: 'Operator console ready' },
      { at: now - 3400, text: 'Wrist camera fixture loaded' },
      { at: now - 8200, text: 'Simulation workspace initialized' },
    ],
    toast: null,
  }
}
export const usePlant = create<State>()(
  persist(() => freshState(), {
    name: 'fanuc-maintenance-demo-v1',
    partialize: (s) => ({ ...s, toast: null }),
    merge: (persisted, current) => {
      const { bay, ...saved } = (persisted ?? {}) as Partial<State> & {bay?: BayState}
      const s = { ...current, ...saved }
      if (bay && !saved.bays) s.bays = { [driveInfo(initialTarget).marker]: bay }
      const interrupted = s.active ?? s.pending
      if (interrupted) {
        s.recovery ||=
          interrupted.operation === 'HDD removal' && bayState(s, interrupted.target) === 'GRASPED'
        s.history = [
          {
            ...interrupted,
            end: Date.now(),
            result: s.recovery ? 'Recovery Required' : 'Cancelled',
            reason: 'Browser session interrupted',
          },
          ...s.history,
        ]
      }
      return {
        ...s,
        settings: { ...s.settings, rack: initialTarget.rack, server: initialTarget.server },
        active: null,
        pending: null,
        target: { ...initialTarget },
      }
    },
  }),
)
export const get = usePlant.getState
export const set = usePlant.setState
export function bayState(s: Pick<State, 'bays'>, target: Target): BayState {
  return s.bays[driveInfo(target).marker] ?? 'LATCHED'
}
export function notify(text: string) {
  const at = Date.now()
  set((s) => ({
    events: [{ at, text }, ...s.events].slice(0, 60),
    toast: { id: at, text },
  }))
}
export function selectTarget(change: Partial<Target>) {
  set((s) => ({ target: { ...s.target, ...change } }))
}

/** Clear browser-side HDD occupancy after a fresh Gazebo/coordinator session. */
export function resetHddSession(instance?: string) {
  set((s) => ({
    hddInstance: instance ?? s.hddInstance,
    bays: {},
    active: s.active?.operation === 'HDD removal' ? null : s.active,
    pending: s.pending?.operation === 'HDD removal' ? null : s.pending,
    recovery: false,
    toast: { id: Date.now(), text: 'HDD removal dashboard session reset' },
    events: [
      { at: Date.now(), text: 'HDD removal session reset for the current Gazebo run' },
      ...s.events,
    ].slice(0, 60),
  }))
}

export function configure(change: Partial<Settings>) {
  set((s) => ({ settings: { ...s.settings, ...change } }))
}

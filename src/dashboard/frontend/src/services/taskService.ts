import { chassis, driveInfo, location } from '../config/targets'
import { stages } from '../mocks/data'
import { bayState, get, notify, set } from '../store'
import type {
  MaintenanceJob,
  Operation,
  Result,
  Scenario,
  Target,
} from '../types'
import { inspect } from './visionService'

export function blocked() {
  const s = get()
  return s.recovery
    ? 'Recovery required. Motion is locked.'
    : s.active || s.pending
      ? 'Another job owns the robot.'
      : ''
}
export function removalBlock(t: Target) {
  const bay = bayState(get(), t)
  return (
    blocked() ||
    (!driveInfo(t).configured
      ? 'Select a drive in rack 3.'
      : bay !== 'LATCHED'
        ? `Drive is ${bay}; a latched drive is required.`
        : '')
  )
}
export function start(
  operation: Operation,
  target: Target,
  scenario: Scenario = 'Nominal',
  distance = get().settings.distance,
  command?: string,
  posePreparation?: string,
) {
  const error = operation === 'Inspection' ? blocked() : removalBlock(target)
  if (error) {
    notify(error)
    return false
  }
  if (!Number.isFinite(distance) || distance < 100 || distance > 500) {
    notify('Inspection distance must be 100–500 mm.')
    return false
  }
  const now = Date.now()
  const job: MaintenanceJob = {
    id: `${operation === 'Inspection' ? 'INS' : 'HDD'}-${crypto.randomUUID().slice(0, 8).toUpperCase()}`,
    operation,
    target: { ...target },
    operator: 'Local operator',
    distance,
    scenario,
    posePreparation,
    command:
      command ??
      `${operation}: ${location(target)}${operation === 'HDD removal' ? ` / drive ${target.drive}` : ''}`,
    start: now,
    index: 0,
    timeline: [{ stage: stages[operation][0], at: now }],
  }
  if (operation === 'HDD removal') {
    job.index = 1
    job.timeline.push({ stage: stages[operation][1], at: now })
    set({ pending: job })
  } else set({ active: job })
  notify(
    operation === 'Inspection'
      ? 'Inspection started'
      : 'Target validated · approval required',
  )
  return true
}

export function approve(id: string) {
  const { pending, active, recovery } = get()
  if (!pending || pending.id !== id || active || recovery || bayState(get(), pending.target) !== 'LATCHED')
    return
  set({
    active: {
      ...pending,
      index: 2,
      timeline: [
        ...pending.timeline,
        { stage: stages['HDD removal'][2], at: Date.now() },
      ],
    },
    pending: null,
  })
  notify(`Removal approved for ${location(pending.target)} / drive ${pending.target.drive}`)
}
function finish(job: MaintenanceJob, result: Result, reason?: string) {
  const completed: MaintenanceJob = {
    ...job,
    end: Date.now(),
    result,
    reason,
  }
  set((s) => ({
    active: null,
    pending: null,
    history: [completed, ...s.history],
    recovery: s.recovery || result === 'Recovery Required',
  }))
  notify(`${job.operation} · ${result}`)
}
export function cancel() {
  const { pending, active } = get()
  const job = active ?? pending
  if (!job) {
    notify('No active mock job')
    return
  }
  const held = job.operation === 'HDD removal' && bayState(get(), job.target) === 'GRASPED'
  finish(
    job,
    held ? 'Recovery Required' : 'Cancelled',
    held
      ? 'Drive held. Gripper retained; automatic reset disabled.'
      : 'Stopped by operator',
  )
}
export function advance() {
  const s = get(),
    job = s.active
  if (!job || job.posePreparation) return
  const index = job.index + 1,
    list = stages[job.operation]
  const next = {
    ...job,
    index,
    timeline: [...job.timeline, { stage: list[index], at: Date.now() }],
  }
  if (job.operation === 'Inspection') {
    if (
      (index === 2 && job.scenario === 'Missing marker') ||
      index === list.length - 1
    ) {
      if (job.scenario === 'Missing marker')
        next.timeline[next.timeline.length - 1].stage =
          'Marker search timed out'
      next.report = inspect(job.target, job.scenario, s.settings.confidence)
      set({
        readings: {
          ...s.readings,
          [chassis(job.target).id]: next.report.readings,
        },
      })
      const partial = next.report.health === 'Inconclusive'
      finish(
        next,
        partial ? 'Inconclusive' : 'Completed',
        partial ? `Incomplete evidence · ${job.scenario}` : undefined,
      )
      return
    }
  } else {
    const states = { 6: 'PRESSED', 8: 'EJECTED', 11: 'GRASPED', 15: 'PLACED' } as const
    const bay = states[index as keyof typeof states]
    if (bay) set({ bays: { ...s.bays, [driveInfo(job.target).marker]: bay } })
    if (index === list.length - 1) {
      finish(next, 'Completed')
      return
    }
  }
  set({ active: next })
}

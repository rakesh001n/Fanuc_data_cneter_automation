import { chassis, driveInfo, location } from '../config/targets'
import { stages } from '../mocks/data'
import { get, notify, set } from '../store'
import type {
  MaintenanceJob,
  Operation,
  Result,
  Scenario,
  Target,
} from '../types'
import { frame, inspect } from './visionService'
import type { Snapshot } from './monitorService'

export function blocked() {
  const s = get()
  return s.recovery
    ? 'Recovery required. Motion is locked.'
    : s.active || s.pending
      ? 'Another job owns the robot.'
      : ''
}
export function removalBlock(t: Target) {
  return (
    blocked() ||
    (!driveInfo(t).configured
      ? 'Only rack 03 / server 02 / drive 1 is configured.'
      : get().bay !== 'LATCHED'
        ? `Drive is ${get().bay}; a latched drive is required.`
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

export async function startInspectionAtPerception(target: Target, scenario: Scenario, distance: number) {
  if (!start('Inspection', target, scenario, distance, undefined, 'Checking measured arm pose…')) return
  const id = get().active!.id
  const currentJob = () => {
    const job = get().active
    return job?.id === id ? job : null
  }
  try {
    const response = await fetch('/monitor-api/robot', {
      cache: 'no-store', signal: AbortSignal.timeout(3000),
    })
    if (!response.ok) throw new Error('Robot monitor unavailable.')
    const snapshot: Snapshot = await response.json()
    const { armJoints, savedArmPoses, sendArmTarget } = await import('./moveitRosbridgeService')
    const sample = snapshot.telemetry?.streams.joints
    const measured = sample?.value
    if (snapshot.state !== 'live' || sample?.state !== 'live' || !measured ||
        !armJoints.every(name => Number.isFinite(measured[name]))) {
      throw new Error('Fresh feedback for all six arm joints is required.')
    }
    if (!currentJob()) return
    const pose = savedArmPoses.perception_pose
    // Match the gateway's default measured-arrival tolerance (radians).
    if (!armJoints.every(name => Math.abs(measured[name] - pose[name]) <= 0.02)) {
      const progress = (message: string) => {
        const job = currentJob()
        if (job) set({active: {...job, posePreparation: message}})
      }
      progress('Moving to perception_pose…')
      const result = await sendArmTarget('perception_pose', pose, status => progress(status.message))
      if (result.state !== 'succeeded') throw new Error(result.message)
    }
    const job = currentJob()
    if (job) set({active: {...job, posePreparation: undefined}})
  } catch (error) {
    const job = currentJob()
    if (job) finish(job, 'Failed', `Pose check: ${error instanceof Error ? error.message : 'Robot unavailable'}`)
  }
}
export function approve(id: string) {
  const { pending, active, recovery, bay } = get()
  if (!pending || pending.id !== id || active || recovery || bay !== 'LATCHED')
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
  notify('Removal approved for drive 1')
}
function finish(job: MaintenanceJob, result: Result, reason?: string) {
  const completed: MaintenanceJob = {
    ...job,
    end: Date.now(),
    result,
    reason,
    evidence:
      job.report?.frame ??
      frame(
        job.target,
        job.operation === 'Inspection' ? 'Status Detection' : 'HDD Detection',
        true,
        true,
      ),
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
  const { pending, active, bay } = get()
  const job = active ?? pending
  if (!job) {
    notify('No active mock job')
    return
  }
  const held = job.operation === 'HDD removal' && bay === 'GRASPED'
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
    if (index === 6) set({ bay: 'PRESSED' })
    if (index === 8) set({ bay: 'EJECTED' })
    if (index === 11) set({ bay: 'GRASPED' })
    if (index === 15) set({ bay: 'PLACED' })
    if (index === list.length - 1) {
      finish(next, 'Completed')
      return
    }
  }
  set({ active: next })
}

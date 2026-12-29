import { components, initialTarget } from '../config/targets'
import type {
  Indicator,
  MaintenanceJob,
  Operation,
  Settings,
  SystemHealth,
} from '../types'

export const stages: Record<Operation, string[]> = {
  Inspection: [
    'Initializing',
    'Searching for chassis marker',
    'Marker identified',
    'Estimating 3D pose',
    'Planning robot motion',
    'Moving to inspection pose',
    'Verifying alignment',
    'Detecting status indicators',
    'Classifying indicator colors',
    'Inspection complete',
  ],
  'HDD removal': [
    'Target validation',
    'Waiting for approval',
    'HDD detection',
    'Button localization',
    'Motion planning',
    'Prepress approach',
    'Button pressing',
    'Tool retraction',
    'HDD ejection',
    'Grasp pose estimation',
    'Gripper closing',
    'Grasp verification',
    'HDD extraction',
    'Moving to AMR deck',
    'HDD placement',
    'Gripper opening',
    'Robot retreat',
    'Complete',
  ],
}
export const settings: Settings = {
  theme: 'Dark',
  rack: 3,
  server: 2,
  distance: 250,
  confidence: 80,
  notifications: true,
  rate: 1,
  speed: 1,
  backend: '',
  websocket: '',
}
export const systemHealth: SystemHealth = {
  ROS: 'Disconnected',
  Gazebo: 'Ready',
  MoveIt: 'Ready',
  Camera: 'Online',
}
export const scenarios = [
  'Nominal',
  'Missing marker',
  'Stale report',
  'Occluded indicator',
  'False positive',
  'False negative',
  'Unknown color',
] as const
export function baseline(time = Date.now()): Indicator[] {
  return components.map((component, i) => ({
    component,
    color: 'Green',
    confidence: [99, 97, 99, 95, 98, 96][i],
    time,
  }))
}
export function initialHistory(): MaintenanceJob[] {
  return Array.from({ length: 6 }, (_, i) => {
    const start = Date.now() - (i + 1) * 1540000
    const target = { ...initialTarget, server: (i % 4) + 1 }
    const result = i === 2 ? 'Inconclusive' : i === 4 ? 'Failed' : 'Completed'
    const list = stages.Inspection.slice(0, result === 'Completed' ? 10 : 3)
    return {
      id: `INS-00${106 - i}`,
      operation: 'Inspection',
      operator: 'Demo operator',
      target,
      distance: 250,
      scenario: 'Nominal',
      command: `Inspect rack 3 server ${target.server}`,
      start,
      end: start + list.length * 1200,
      result,
      reason:
        result === 'Inconclusive'
          ? 'Marker not visible'
          : result === 'Failed'
            ? 'Planner unavailable'
            : undefined,
      index: list.length - 1,
      timeline: list.map((stage, n) => ({ stage, at: start + n * 1200 })),
    }
  })
}

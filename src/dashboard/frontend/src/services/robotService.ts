import { bayState, get } from '../store'
import type { RobotState } from '../types'

export function robotAt(ms: number): RobotState {
  const s = get()
  const { active } = s
  const bay = bayState(s, active?.target ?? s.target)
  const t = ms / 1000,
    moving = !!active
  const pressing = active?.operation === 'HDD removal' && active.index === 6
  return {
    joints: [-1, 37, -98, 177, -125, -182].map((base, i) => ({
      name: `J${i + 1}`,
      angle: base + Math.sin(t / 2 + i) * (moving ? 8 : 0.04),
      velocity: Math.cos(t / 2 + i) * (moving ? 4 : 0.02),
      limit: [180, 150, 165, 200, 180, 360][i],
    })),
    force: pressing ? 3 + Math.sin(t * 4) * 0.8 : 0,
    held: Object.values(s.bays).includes('GRASPED'),
    opening: Object.values(s.bays).includes('GRASPED') ? 18 : 72,
    ejection: ['EJECTED', 'GRASPED', 'PLACED'].includes(bay) ? 100 : 0,
    pose: [415 + (moving ? Math.sin(t) * 8 : 0), -84, 540, 180, -2, 90],
  }
}

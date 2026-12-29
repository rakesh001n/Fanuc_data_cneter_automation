import { useEffect, useState } from 'react'
import { Badge, Button, KV, Panel, useClock } from '../components/common'
import { Rack, Selectors } from '../components/Rack'
import { Stepper, TaskPanel } from '../components/Operations'
import { Trend } from '../components/Trend'
import { chassis, driveInfo } from '../config/targets'
import { removalBlock, start } from '../services/taskService'
import { robotAt } from '../services/robotService'
import { usePlant } from '../store'

export default function HDDMaintenance() {
  const { target, active, pending, history, bay, recovery } = usePlant(),
    t = useClock()
  const info = driveInfo(target),
    reason = removalBlock(target),
    robot = robotAt(t)
  const [points, update] = useState<{ t: number; Force: number }[]>([])
  useEffect(
    () => update((p) => [...p.slice(-39), { t, Force: robot.force }]),
    [t, robot.force],
  )
  const latest = history.find((j) => j.operation === 'HDD removal')
  return (
    <>
      <div className="grid-two">
        <Rack />
        <Panel
          title="Removal target"
          extra={
            <Badge tone={info.configured ? 'green' : 'amber'}>
              {info.configured ? 'CONFIGURED' : 'UNAVAILABLE'}
            </Badge>
          }
        >
          <Selectors drive />
          <KV
            pairs={[
              ['Chassis marker', chassis(target).marker],
              ['HDD marker / bay ID', info.marker],
              ['Internal slot', info.slot],
              ['Drive state', info.configured ? bay : 'LATCHED'],
              ['Destination', 'AMR deck'],
            ]}
          />
          <Button
            variant="default"
            disabled={!!reason}
            onClick={() => start('HDD removal', target)}
          >
            Start Removal
          </Button>
          <small>
            {reason || 'Approval required before simulated motion.'}
          </small>
        </Panel>
      </div>
      {recovery && (
        <div className="warning">
          RECOVERY REQUIRED · Drive held. Automatic reset is locked.
        </div>
      )}
      <div className="grid-two">
        <TaskPanel />
        <Panel title="Deck and tooling">
          <KV
            pairs={[
              ['AMR deck', bay === 'PLACED' ? 'Occupied · drive 1' : 'Empty'],
              ['Gripper opening', `${robot.opening} mm`],
              ['Ejection distance', `${robot.ejection} mm`],
              ['Configured bay', bay],
            ]}
          />
        </Panel>
      </div>
      <div className="grid-two">
        <Panel title="Press force" extra={<Badge>NEWTONS</Badge>}>
          <Trend data={points} series={['Force']} unit="N" />
        </Panel>
        <Panel title="Removal sequence">
          <Stepper
            operation="HDD removal"
            job={
              active?.operation === 'HDD removal' ? active : (pending ?? latest)
            }
          />
        </Panel>
      </div>
    </>
  )
}

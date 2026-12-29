import { useEffect, useState } from 'react'
import { Badge, KV, Panel, useClock } from '../components/common'
import { Trend } from '../components/Trend'
import { robotAt } from '../services/robotService'
import { usePlant } from '../store'

export default function RobotMonitoring() {
  const now = useClock(),
    r = robotAt(now),
    { active, recovery, bay } = usePlant()
  const [data, tick] = useState<Record<string, number>[]>([])
  useEffect(() => {
    const joints = robotAt(now).joints
    tick((old) => [
      ...old.slice(-59),
      { t: now, ...Object.fromEntries(joints.map((j) => [j.name, j.angle])) },
    ])
  }, [now])
  return (
    <>
      <div className="joint-grid">
        {r.joints.map((j) => (
          <div className="metric" key={j.name}>
            <div className="row between">
              <b>{j.name}</b>
              <Badge tone="green">OK</Badge>
            </div>
            <strong>{j.angle.toFixed(1)}°</strong>
            <small>
              {j.velocity.toFixed(2)}°/s · limit ±{j.limit}°
            </small>
            <progress
              max="100"
              value={((j.angle + j.limit) / (2 * j.limit)) * 100}
            />
            <small>
              {Math.round(((j.angle + j.limit) / (2 * j.limit)) * 100)}% of
              simulated range
            </small>
          </div>
        ))}
      </div>
      <div className="grid-two">
        <Panel title="Joint position history" extra={<Badge>DEGREES</Badge>}>
          <Trend data={data} series={r.joints.map((j) => j.name)} unit="°" />
          <div className="legend">
            J1 yellow · J2 blue · J3 green · J4 violet · J5 pink · J6 amber
          </div>
        </Panel>
        <Panel title="Manipulator view" extra={<Badge>SCHEMATIC</Badge>}>
          <svg
            className="robot-figure"
            viewBox="0 0 400 170"
            aria-label="Technical arm schematic"
          >
            <path d="M15 146h365" stroke="#526171" />
            <path
              d="M68 145v-16h74v16 M105 126l22-72 85 25 39-43 35 17"
              fill="none"
              stroke="#d5a900"
              strokeWidth="16"
              strokeLinejoin="round"
            />
            {[
              [105, 126],
              [127, 54],
              [212, 79],
              [251, 36],
              [286, 53],
            ].map(([x, y]) => (
              <circle
                key={x}
                cx={x}
                cy={y}
                r="8"
                fill="#303c46"
                stroke="#ffd400"
                strokeWidth="3"
              />
            ))}
            <path
              d="M287 52l15-8m-14 12l12 8"
              stroke="#9faebc"
              strokeWidth="5"
            />
          </svg>
          <small>
            CRX-3iA · Future URDF viewer reserved here. Static illustration.
          </small>
        </Panel>
      </div>
      <div className="grid-two">
        <Panel title="End-effector pose">
          <KV
            pairs={['X', 'Y', 'Z', 'Roll', 'Pitch', 'Yaw'].map((k, i) => [
              k,
              `${r.pose[i].toFixed(1)} ${i < 3 ? 'mm' : '°'}`,
            ])}
          />
        </Panel>
        <Panel title="Controller telemetry">
          <KV
            pairs={[
              ['Gripper', `${r.opening} mm · ${r.held ? 'holding' : 'open'}`],
              ['Press force', `${r.force.toFixed(2)} N`],
              ['Bay state', bay],
              ['AMR (x, y, yaw)', '0.00 m / −0.85 m / 90°'],
              ['Arm controller', recovery ? 'Held' : 'Active · simulated'],
              ['Motion planner', active ? 'Processing' : 'Standby'],
            ]}
          />
        </Panel>
      </div>
    </>
  )
}

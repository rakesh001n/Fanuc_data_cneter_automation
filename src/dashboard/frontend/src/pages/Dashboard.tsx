import {
  Activity,
  ArrowUpRight,
  CheckCheck,
  Server,
  ShieldAlert,
} from 'lucide-react'
import { Link } from 'react-router-dom'
import { CameraViewer } from '../components/Camera'
import { Events, Health, TaskPanel } from '../components/Operations'
import { chassis, location } from '../config/targets'
import { usePlant } from '../store'

export default function Dashboard() {
  const { active, faults, history, recovery, target } = usePlant()
  const metrics = [
    {
      label: 'Robot status',
      value: recovery ? 'Recovery' : active ? 'Working' : 'Ready',
      info: 'FANUC CRX-3iA',
      icon: Activity,
      tone: recovery ? 'red' : 'green',
      to: '/robot',
    },
    {
      label: 'Servers monitored',
      value: '1',
      info: 'Rack 3 · Server 2',
      icon: Server,
      tone: 'blue',
      to: '/inspection',
    },
    {
      label: 'Active faults',
      value: String(faults.filter((f) => f.fault && f.serverId === chassis(target).id).length).padStart(2, '0'),
      info: 'Injected in simulation',
      icon: ShieldAlert,
      tone: 'amber',
      to: '/faults',
    },
    {
      label: 'Tasks completed',
      value: String(
        history.filter((j) => j.result === 'Completed' && j.target.rack === target.rack && j.target.server === target.server).length,
      ).padStart(2, '0'),
      info: 'Local job history',
      icon: CheckCheck,
      tone: 'yellow',
      to: '/history',
    },
  ]
  return (
    <>
      <div className="page-intro">
        <div>
          <span className="eyebrow">OPERATIONS / OVERVIEW</span>
          <h1>Operations overview</h1>
          <p>
            Robot readiness, camera evidence and server health in one place.
          </p>
        </div>
        <Link className="link-chip" to="/demo/inspection">
          {location(target)} <ArrowUpRight size={15} />
        </Link>
      </div>
      <div className="metric-grid">
        {metrics.map((m) => (
          <Link className="metric" to={`/demo${m.to}`} key={m.label}>
            <div className="row between">
              <span>{m.label}</span>
              <m.icon size={17} className={'tone-' + m.tone} />
            </div>
            <strong>{m.value}</strong>
            <small>{m.info}</small>
          </Link>
        ))}
      </div>
      <div className="grid-wide">
        <CameraViewer />
        <Health />
      </div>
      <div className="grid-two">
        <TaskPanel />
        <Events />
      </div>
    </>
  )
}

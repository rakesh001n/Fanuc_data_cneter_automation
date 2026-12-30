import { lazy, Suspense, useEffect, useState } from 'react'
import {
  Activity,
  Bell,
  Bot,
  ChevronLeft,
  ChevronRight,
  CircuitBoard,
  Crosshair,
  HardDrive,
  History,
  LayoutDashboard,
  Menu,
  ScanLine,
  Settings as Gear,
  ShieldAlert,
  Square,
  X,
} from 'lucide-react'
import {
  BrowserRouter,
  NavLink,
  Navigate,
  Route,
  Routes,
  useLocation,
} from 'react-router-dom'
import { Badge, Button, KV, Modal, useClock } from './components/common'
import { Console } from './components/Console'
import { chassis, driveInfo, location } from './config/targets'
import { stages, systemHealth } from './mocks/data'
import { advance, approve, cancel } from './services/taskService'
import { get, set, usePlant } from './store'
import { clock } from './utils/files'
import Dashboard from './pages/Dashboard'
import './styles.css'

const Inspection = lazy(() => import('./pages/Inspection'))
const HDDMaintenance = lazy(() => import('./pages/HDDMaintenance'))
const FaultSimulation = lazy(() => import('./pages/FaultSimulation'))
const RobotMonitoring = lazy(() => import('./pages/RobotMonitoring'))
const VisionSystem = lazy(() => import('./pages/VisionSystem'))
const TaskHistory = lazy(() => import('./pages/TaskHistory'))
const Settings = lazy(() => import('./pages/Settings'))
const LiveMonitor = lazy(() => import('./pages/LiveMonitor'))

const pages = [
  {
    path: '/',
    name: 'Dashboard',
    icon: LayoutDashboard,
    page: Dashboard,
    desc: '',
  },
  {
    path: '/inspection',
    name: 'Server Inspection',
    icon: ScanLine,
    page: Inspection,
    desc: 'Identify a chassis, align the wrist camera and verify indicator health.',
  },
  {
    path: '/maintenance',
    name: 'HDD Maintenance',
    icon: HardDrive,
    page: HDDMaintenance,
    desc: 'Validate a drive target and supervise its removal to the AMR deck.',
  },
  {
    path: '/faults',
    name: 'Fault Simulation',
    icon: ShieldAlert,
    page: FaultSimulation,
    desc: 'Inject indicator states and compare independent vision observations.',
  },
  {
    path: '/robot',
    name: 'Robot Monitoring',
    icon: Bot,
    page: RobotMonitoring,
    desc: 'Joint motion, controller health and mobile manipulator telemetry.',
  },
  {
    path: '/vision',
    name: 'Vision System',
    icon: Crosshair,
    page: VisionSystem,
    desc: 'Inspect RGB-D imagery, model predictions and indicator regions.',
  },
  {
    path: '/history',
    name: 'Task History',
    icon: History,
    page: TaskHistory,
    desc: 'Review job outcomes, execution timelines and captured evidence.',
  },
  {
    path: '/settings',
    name: 'Settings',
    icon: Gear,
    page: Settings,
    desc: 'Configure your local operator station and simulation preferences.',
  },
]
function Header({ title, toggle }: { title: string; toggle: () => void }) {
  const now = useClock(),
    { active, pending, recovery, events } = usePlant()
  const [stop, ask] = useState(false),
    [notifications, show] = useState(false)
  return (
    <header className="topbar">
      <div className="row">
        <button
          className="mobile-menu icon-btn"
          aria-label="Open navigation"
          onClick={toggle}
        >
          <Menu size={19} />
        </button>
        <b>{title}</b>
        <Badge tone="yellow">SIMULATION</Badge>
      </div>
      <div
        className="services"
        title="Simulated status indicators; ROS is disconnected"
      >
        {Object.entries(systemHealth).map(([k, v]) => (
          <span key={k}>
            <i className={`dot ${k === 'ROS' ? '' : 'green'}`} />
            {k === 'ROS' ? 'ROS 2' : k} <em>{v}</em>
          </span>
        ))}
      </div>
      <div className="row">
        <span className="operational">
          {recovery ? 'Recovery' : active ? 'Working' : 'Ready'}
        </span>
        <time title={new Date(now).toLocaleString()}>
          <small>
            {new Date(now).toLocaleDateString(undefined, {
              month: 'short',
              day: '2-digit',
            })}
          </small>
          {clock(now)}
        </time>
        <button
          className="icon-btn"
          aria-label="Notifications"
          onClick={() => show(true)}
        >
          <Bell size={16} />
        </button>
        <Button variant="destructive" onClick={() => ask(true)}>
          <Square size={11} fill="currentColor" />
          STOP
        </Button>
      </div>
      <Modal
        open={notifications}
        title="Notification center"
        description="Recent local system activity."
        onClose={() => show(false)}
      >
        {events.slice(0, 20).map((e, i) => (
          <div key={i} className="event">
            <span>{e.text}</span>
            <code>{clock(e.at)}</code>
          </div>
        ))}
      </Modal>
      <Modal
        open={stop}
        title="Stop mock task?"
        description="Simulation control only. This is not a hardware emergency stop."
        onClose={() => ask(false)}
      >
        <p>
          {active
            ? `${active.operation}: ${stages[active.operation][active.index]}`
            : pending
              ? 'Awaiting drive approval'
              : 'No mock task is running.'}
        </p>
        <div className="actions">
          <Button onClick={() => ask(false)}>Back</Button>
          <Button
            variant="destructive"
            disabled={!active && !pending}
            onClick={() => {
              cancel()
              ask(false)
            }}
          >
            Stop mock task
          </Button>
        </div>
      </Modal>
    </header>
  )
}
function Shell({ live = false }: { live?: boolean }) {
  const { pathname } = useLocation()
  const page = pages.find((p) => `/demo${p.path}` === pathname) ?? pages[0]
  const [compact, collapse] = useState(false),
    [mobile, open] = useState(false)
  const { settings, pending, toast } = usePlant()
  useEffect(() => {
    document.documentElement.dataset.theme = settings.theme.toLowerCase()
  }, [settings.theme])
  useEffect(() => {
    if (live) return
    const id = setInterval(advance, 1200 / settings.speed)
    return () => clearInterval(id)
  }, [settings.speed, live])
  useEffect(() => {
    if (toast) {
      const id = setTimeout(() => {
        if (get().toast === toast) set({ toast: null })
      }, 3200)
      return () => clearTimeout(id)
    }
  }, [toast])
  useEffect(() => {
    open(false)
    document.querySelector('main')?.scrollTo(0, 0)
  }, [page.path])
  return (
    <div
      className={`shell ${compact ? 'compact' : ''} ${mobile ? 'mobile-open' : ''}`}
    >
      {mobile && (
        <button
          className="nav-backdrop"
          aria-label="Close navigation"
          onClick={() => open(false)}
        />
      )}
      <aside className="sidebar">
        <div className="brand">
          <div className="logo">
            <CircuitBoard size={23} />
          </div>
          <div>
            <b>
              FANUC<span> / DC</span>
            </b>
            <small>Datacenter Automation</small>
          </div>
        </div>
        <span className="nav-label">CONTROL STATION</span>
        <nav>
          <NavLink to="/live" className={live ? 'active' : ''} title="Live monitor"><Activity size={17}/><span>Live monitor</span></NavLink>
          {pages.map((p, i) => (
            <NavLink
              end
              key={p.path}
              title={p.name}
               to={`/demo${p.path}`}
              className={({ isActive }) =>
                `${isActive ? 'active' : ''} ${i === 6 ? 'nav-break' : ''}`
              }
            >
              <p.icon size={17} />
              <span>{p.name}</span>
            </NavLink>
          ))}
        </nav>
        <div className="side-end">
          <div className="station">
            <i className="dot yellow" />
            <div>
              <b>Local workspace</b>
              <small>{live ? 'Read-only ROS monitor' : 'Simulation workspace'}</small>
            </div>
          </div>
          <button
            onClick={() => collapse(!compact)}
            aria-label="Collapse or expand sidebar"
          >
            {compact ? <ChevronRight size={15} /> : <ChevronLeft size={15} />}
            <span>Collapse sidebar</span>
          </button>
        </div>
      </aside>
      {live ? <div className="workspace">
        <header className="topbar"><div className="row">
          <button className="mobile-menu icon-btn" aria-label="Open navigation" onClick={() => open(!mobile)}>
            <Menu size={19}/>
          </button><b>Live monitor</b><Badge tone="blue">READ ONLY · ROS 2</Badge>
        </div></header>
        <Suspense fallback={<p role="status">Opening live monitor…</p>}><LiveMonitor /></Suspense>
      </div> : <div className="workspace">
        <Header title={page.name} toggle={() => open(!mobile)} />
        <main>
          <div className="breadcrumb">
            FANUC DC <ChevronRight size={11} /> CONTROL ROOM{' '}
            <ChevronRight size={11} /> {page.name.toUpperCase()}
          </div>
          <div className="product-title">Datacenter Maintenance Control</div>
          {page.path !== '/' && (
            <div className="page-intro">
              <div>
                <h1>{page.name}</h1>
                <p>{page.desc}</p>
              </div>
            </div>
          )}
          <Suspense fallback={<p role="status">Loading control panel…</p>}>
            <Routes>
              {pages.map((p) => (
                <Route key={p.path} path={p.path.slice(1)} element={<p.page />} />
              ))}
              <Route path="*" element={<Navigate to="/" replace />} />
            </Routes>
          </Suspense>
        </main>
        <Console />
      </div>}
      {!live && toast && settings.notifications && (
        <div className="toast" role="status">
          <Activity size={15} />
          {toast.text}
          <button
            aria-label="Dismiss notification"
            onClick={() => set({ toast: null })}
          >
            <X size={13} />
          </button>
        </div>
      )}
      <Modal
        open={!live && !!pending}
        title="Approve HDD removal"
        description="Verify the resolved physical target. This operation is simulated locally."
        onClose={cancel}
      >
        {pending && (
          <>
            <KV
              pairs={[
                [
                  'Target',
                  `${location(pending.target)} / Drive ${pending.target.drive}`,
                ],
                ['Chassis marker', chassis(pending.target).marker],
                ['HDD marker', driveInfo(pending.target).marker],
                ['Internal bay', driveInfo(pending.target).slot],
                ['Destination', 'AMR deck'],
                ['Job ID', pending.id],
              ]}
            />
            <div className="actions">
              <Button onClick={cancel}>Decline</Button>
              <Button variant="default" onClick={() => approve(pending.id)}>
                Approve removal
              </Button>
            </div>
          </>
        )}
      </Modal>
    </div>
  )
}
export default function App() {
  return (
    <BrowserRouter>
      <Routes>
        <Route path="/demo/*" element={<Shell />} />
        {pages.slice(1).map(p => <Route key={p.path} path={p.path} element={<Navigate to={`/demo${p.path}`} replace />} />)}
        {['/', '/live'].map(path => <Route key={path} path={path} element={<Shell live/>} />)}
        <Route path="*" element={<Navigate to="/" replace />} />
      </Routes>
    </BrowserRouter>
  )
}

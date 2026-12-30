export type Target = { rack: number; server: number; drive: number }
export type ComponentName =
  | 'Data'
  | 'Temperature'
  | 'Power'
  | 'PCIe'
  | 'Memory'
  | 'Overall Status'
export type Color = 'Green' | 'Red' | 'Unknown' | 'Not Observed'
export type Indicator = {
  component: ComponentName
  color: Color
  confidence: number | null
  time: number
}
export type Server = {
  id: string
  marker: number
  rack: number
  server: number
}
export type Scenario =
  | 'Nominal'
  | 'Missing marker'
  | 'Stale report'
  | 'Occluded indicator'
  | 'False positive'
  | 'False negative'
  | 'Unknown color'
export type FaultEvent = {
  serverId: string
  component: ComponentName
  rgb: string
  fault: boolean
  at: number
}
export type Detection = {
  label: string
  confidence: number
  box: [number, number, number, number]
  color: Color
  marker: number
  serverId: string
}
export type CameraMode =
  | 'RGB Camera'
  | 'Depth Camera'
  | 'HDD Detection'
  | 'Status Detection'
export type CameraFrame = {
  mode: CameraMode
  timestamp: number
  target: Target
  boxes: boolean
  tags: boolean
  detections: Detection[]
}
export type Operation = 'Inspection' | 'HDD removal'
export type Result =
  | 'Completed'
  | 'Failed'
  | 'Cancelled'
  | 'Inconclusive'
  | 'Recovery Required'
export type BayState = 'LATCHED' | 'PRESSED' | 'EJECTED' | 'GRASPED' | 'PLACED'
export type InspectionResult = {
  readings: Indicator[]
  health: string
  faults: string[]
  frame: CameraFrame
}
export type TaskProgress = {
  index: number
  timeline: { stage: string; at: number }[]
}
export type MaintenanceJob = TaskProgress & {
  posePreparation?: string
  id: string
  operation: Operation
  command: string
  operator: string
  target: Target
  start: number
  distance: number
  scenario: Scenario
  end?: number
  result?: Result
  reason?: string
  report?: InspectionResult
  evidence?: CameraFrame
}
export type JointState = {
  name: string
  angle: number
  velocity: number
  limit: number
}
export type RobotState = {
  joints: JointState[]
  opening: number
  force: number
  ejection: number
  held: boolean
  pose: number[]
}
export type SystemHealth = {
  ROS: string
  Gazebo: string
  MoveIt: string
  Camera: string
}
export type Settings = {
  theme: 'Dark' | 'Light'
  rack: number
  server: number
  distance: number
  confidence: number
  notifications: boolean
  rate: number
  speed: number
  backend: string
  websocket: string
}

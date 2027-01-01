# FANUC Datacenter Automation · Datacenter Maintenance Control

The ROS dashboard opens at **`/`** (also `/live`). It shows live telemetry and exposes the HDD removal controls when Gazebo is launched in dashboard HDD mode. See [the dashboard runbook](../../../RUN_DASHBOARD_COMMANDS.txt) for startup and approval steps. The separate **`/demo`** dashboard keeps its mock workflows; its STOP button cancels a mock job only.

## Run

Use Node.js 22.12+ and npm. From the repository root:

```bash
cd src/dashboard/frontend
npm install
npm run dev
```

Open the local URL printed by Vite (normally **http://127.0.0.1:5173**). The mock view needs no ROS environment. The dev script watches and rebuilds the app; refresh the browser to see edits. It serves built assets rather than injecting Vite's WebSocket-based hot reload client. Fonts and imagery are served locally.

```bash
npm run build                 # strict TypeScript check and production bundle in dist/
npm run preview               # serve the production build
npx playwright install chromium
npm test                      # automated browser regression tests on local port 4179
```

Static hosting requires an `index.html` fallback for React Router paths such as `/inspection`.

## Live detector monitoring (read only)

Keep the status-light detector running in its normal ROS session. In a separate terminal on the same machine, use the same `ROS_DOMAIN_ID` and ROS middleware configuration:

```bash
cd ~/Datacenter_ws
source /opt/ros/humble/setup.bash
/usr/bin/python3 src/dashboard/monitor/bridge.py
```

The bridge defaults to Gazebo time. For a wall-clock camera append `--ros-args -p use_sim_time:=false`. For the HDD workflow, match the terminal launch's simulator bay by appending `--ros-args -p bay_id:=1` (bridge default `1`, supported IDs `0`–`23`). The browser's rack/server/drive selectors only look up expected markers. They do not change the monitored bay or command the detector.

The loopback bridge exposes read-only GET endpoints on port 8765. The camera monitor polls once per second. Robot Monitoring polls a separate image-free endpoint about five times per second. Inspection images from `/status_lights/annotated` must match `/status_lights/detections` by ROS capture stamp, optical frame and dimensions. A missing target, missing image, detector error, stale report and disconnected bridge are distinct.

| Additional observations | ROS sources |
|---|---|
| HDD detector image and observed marker (independent streams) | `/bay/annotated`, `/targets/bay_marker_id` |
| Simulator bay, contact and button force | `/bay/id_<bay_id>/{state,contact_status,press_force}` |
| Task and grasp stages | `/hdd_task/state`, `/hdd_grasp/state` |
| Robot joint positions | `/joint_states` |

Each stream expires independently after five seconds; stamped streams also check ROS capture age. Topic publishers vary by workflow. A stage published only on transition may go stale while motion continues. The latest 60 observed bay/task/grasp changes remain in bridge memory with receipt timestamps. These are observations since bridge startup, not a persistent job history. The image-free `/monitor-api/robot` endpoint returns live joints, velocities when available, the `base_link → grasp_tcp` TF and a 10 Hz history capped at 30 seconds. No telemetry is saved to mock history or localStorage.

Vite preview and the dev script proxy `/monitor-api/status` and `/monitor-api/robot` to `127.0.0.1:8765`. For another static host, configure both GET routes separately from the SPA fallback. Passive monitoring works without `rosbridge_server`; HDD removal, manual MoveIt commands and Gazebo fault injection use it.

## Walk through a mock shift (`/demo`)

**Live cameras inside the demo:** the overview and `/demo/vision` show wrist RGB, depth and detector annotations; `/demo/inspection` shows wrist RGB or status annotations. Indicator crops require the matching RGB capture, server ID and detector box. Source timestamps are independent unless explicitly matched. Downloads use actual JPEG frames. Demo reports do not archive camera evidence.

`/demo/robot` uses `/joint_states` for the six measured joint cards, the 30-second ROS-time history, and the measured Three.js robot pose. The 3D view also loads the static four-chassis Rack 3 model. **Home pose**, **Perception pose**, and the six sliders change only a local pose preview. They do not publish ROS messages. **Send to Gazebo** is the only control that publishes one target to rosbridge; MoveIt plans with the rack collision geometry, and the view returns to measured joints while the arm moves. Position limits come from the exported arm URDF. The tool pose is measured TF `base_link → grasp_tcp` in mm and degrees. Generate the local visual assets after building the ROS workspace (and again after model changes), before starting or building the frontend:

```bash
cd ~/Datacenter_ws
source /opt/ros/humble/setup.bash
source .amr_install/setup.bash
source install/setup.bash
/usr/bin/python3 src/dashboard/frontend/scripts/export_robot.py
```

The exporter writes `src/dashboard/frontend/public/robot/amr.urdf` and `rack.urdf` plus their meshes. No mesh CDN is used. Dashboard target configuration is `src/dashboard/frontend/src/config/targets.ts`: the default maintenance scene loads Rack 3; its four chassis are selectable.

To enable dashboard motion, launch the simulation with the gateway enabled (leave the one-shot coordinator in plan-only mode), and run rosbridge:

```bash
ros2 launch datacenter_task_manager maintenance_automation.launch.py execute:=false dashboard_control:=true
ros2 launch rosbridge_server rosbridge_websocket_launch.xml
```

If Gazebo, MoveIt, and rosbridge are already running, start only the gateway in another sourced terminal instead of launching a duplicate simulation:

```bash
ros2 run datacenter_task_manager moveit_dashboard_gateway --ros-args -p use_sim_time:=true
```

The Python gateway in `src/datacenter_task_manager/datacenter_task_manager/moveit_dashboard_gateway.py` receives `std_msgs/msg/String` JSON on `/dashboard/move_arm/command` and publishes request-correlated states on `/dashboard/move_arm/status`. It validates six-joint targets, checks fresh feedback and the Rack 3 scene, then sends a collision-checked `moveit_msgs/action/MoveGroup` goal. Browser reconnect does not replay a command. This dashboard path has browser and ROS package tests, but still needs an end-to-end Gazebo motion acceptance run.

**Fault injection:** Fault Simulation has a separate explicit **Apply to Gazebo** action. It calls `/fault_sim/set_indicator` through rosbridge using the contract in `src/datacenter_fault_interfaces/srv/SetIndicator.srv`; mock Inject/Reset actions remain browser-local.

1. On **Dashboard**, inspect the four camera modes. Select a target in **Server Inspection**; the camera and health panel follow that target. The default is bottom-up chassis 2 on rack 3, marker 209.
2. Enter **“Check the lights on rack 3 server 2”** or use **Start Inspection**. Follow the ten stages, then review the readings, timestamp and annotated evidence. Export the report as JSON.
3. In **Fault Simulation**, choose Memory, Fault and the red color. Inject it. The rack lights change immediately; the previous vision readings do not. Select **Run Vision Inspection** to compare the next prediction. Use *False negative* to demonstrate an injected red fault classified as green. Missing markers, stale reports, occlusion, ambiguous colors and confidence filtering can produce inconclusive results.
4. Enter **“Remove drive 1 from rack 3 server 2”**. Check the approval dialog: chassis **209**, drive marker **17**, internal slot **slot_01_bay_1**, destination **AMR deck**. Declining or closing the dialog cancels. Other drives are selectable for inspection but unavailable for removal.
5. Approve the removal. The empty bay and occupied deck appear on release. The job remains active through retreat and only then completes. Open **Task History** for the timeline and evidence, or export the filtered table to CSV.
6. To demonstrate recovery, explicitly reset the local demonstration in Settings, start another removal and cancel after **GRASPED** but before release. The gripper retains the drive, the result becomes **Recovery Required**, and further motion is disabled. Only a deliberate, confirmed demonstration reset clears that state.

For quicker demonstrations, choose **Settings → Simulation speed → 4×**. Navigating away from a page does not stop the job.

## Architecture

| Path | Responsibility |
|---|---|
| `src/App.tsx` | React Router routes, responsive shell, top-level simulator timer, approval and STOP dialogs. |
| `src/pages/` | Overview, inspection, HDD maintenance, fault laboratory, robot telemetry, vision workbench, history and settings. |
| `src/components/` | Reusable rack, camera, evidence, progress, charts, command console, and accessible dialog controls. The local shadcn/ui-style button uses Radix Slot and class-variance-authority; dialogs use Radix focus management. |
| `src/config/targets.ts` | Valid racks/chassis/drives, physical marker mapping and the single configured removal bay. |
| `src/types/`, `src/mocks/` | Domain contracts, scenario definitions, seed jobs, defaults and workflow stages. |
| `src/services/` | Task state transitions, deterministic command parsing, fault injection, simulated vision and joint telemetry. Manual controls and commands call the same task and fault functions. |
| `src/store/` | Zustand store, target selection, preferences, event log and persistence/rehydration rules. |
| `src/utils/files.ts` | In-browser JSON/CSV downloads and display formatting. Camera downloads are standalone SVGs with the local JPEG embedded. |
| Camera views | The overview and live pages use ROS wrist RGB, depth and detector JPEGs. Indicator crops require capture-matched RGB. Demo jobs have no archived camera evidence. |
| `tests/workflows.spec.ts` | Playwright tests covering the main operator journeys, persistence, failure cases and network isolation. |

## Mock data and persistence

The job owns a **snapshot of its target**, so browsing another rack never redirects it. A single store accepts one pending or active motion job per console instance. A root timer advances jobs independently of the current route. Simulation speed changes stage timing; telemetry rate changes sampling. Robot angles, ranges, force curves and alignment metrics are illustrative.

Injected RGB values and operator intent are stored separately from time-stamped inspection results. Changing an injected color does not overwrite an inspection. Predictions are simulated from the indicator color, scenario and confidence threshold. Unknown and unobserved values are never counted as healthy.

History, reports, preferences, event/command history, capture count and workflow state persist in this browser's `localStorage` under `fanuc-maintenance-demo-v1`. Refresh does **not** resume motion: interrupted work is recorded as cancelled, or recovery-required if the drive was held. A job that released its drive leaves the bay empty even if retreat was interrupted. Settings can reset demo data with confirmation. This is not a multi-operator database or a cross-tab robot lock.

## Future integration points (inactive)

- **Task adapter:** replace `start`, `approve`, `cancel` and local stage advancement with a job interface; deliver progress and terminal outcomes into the store. Enforce ownership, approval and idempotency on the backend.
- **Vision adapter:** replace fixture images, `frame`, `detections` and `inspect` with timestamped camera and detection data. Preserve missing/unknown semantics and attach exact evidence to each report.
- **Robot/health adapter:** replace joint, gripper, AMR and service-health fixtures with read-only telemetry. Keep physical safety controls independent of this UI.
- **Fault adapter:** connect injection only if separately authorized later. Keep ground truth and vision predictions as distinct data streams.
- **History adapter:** replace local storage with a durable job/event repository if needed. Integration URL settings currently save text only; they initiate no requests.

## Verification

Verified from `src/dashboard/frontend`: `npm run build` passed the strict TypeScript check and Vite production build. `npm test` passed **9 of 9** Chromium browser tests, including live target selection, independent stream expiry and disconnect behavior. See the [handoff](../../../handoff.md) for separate Gazebo acceptance evidence.

The automated browser suite exercises inspection, fault injection and reinspection, report download, approval, placement and retreat, history, cancellation while holding a drive, interrupted sessions, simulated STOP, false-negative validation, disabled bays and ambiguous prompts. It also checks narrow-screen navigation, image export, light theme, browser errors, external requests and WebSocket creation. These tests validate the frontend simulation only.

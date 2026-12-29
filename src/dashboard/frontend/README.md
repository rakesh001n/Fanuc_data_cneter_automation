# FANUC Datacenter Automation · Datacenter Maintenance Control

An operator console with two separate views: the mock dashboard uses only local fixtures; **Live monitor** reads real detector observations. Neither view can send a robot command. STOP cancels a mock job only.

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
npm test                      # interactive browser regression tests on local port 4179
```

Static hosting requires an `index.html` fallback for React Router paths such as `/inspection`.

## Live detector monitoring (read only)

Keep the status-light detector running in its normal ROS session. In a separate terminal on the same machine, use the same `ROS_DOMAIN_ID` and ROS middleware configuration:

```bash
cd ~/Datacenter_ws
source /opt/ros/humble/setup.bash
/usr/bin/python3 src/dashboard/monitor/bridge.py --ros-args -p use_sim_time:=true
```

Use simulation time for Gazebo; omit the parameter for a wall-clock camera. Restart `npm run dev` if it was running before the monitor proxy was added. Open **Live monitor** in the sidebar or visit `/live`. No motion launch is required just to open the monitor.

The loopback bridge exposes one GET endpoint on port 8765. It subscribes to `/status_lights/detections` and `/status_lights/annotated`, with no command endpoints, ROS control clients, or configurable topic names. The browser polls once per second. The view only shows annotated JPEGs with the report's exact ROS capture stamp, optical frame and dimensions. A missing target, missing image, detector error, stale report and disconnected bridge are distinct. After five seconds without a new capture (or when its ROS clock age is invalid), readings are withheld. Live observations are not written to mock history or localStorage.

Vite preview and the dev script proxy `/monitor-api/status` to `127.0.0.1:8765`. For another static host, configure the same GET route separately from the SPA fallback. This bridge does not require `rosbridge_server`.

## Walk through a shift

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
| `public/server-panel.jpg` | Copy of the project's `docs/server-panel.jpg`. Camera overlays and ROI crops are representative mock evidence, not measurements. |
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

Verified from `src/dashboard/frontend`: `npm run build` passed the strict TypeScript check and Vite production build. `npm test` passed **8 of 8** Chromium browser tests, including the live monitor's target selection and stale-reading behavior.

The automated browser suite exercises inspection, fault injection and reinspection, report download, approval, placement and retreat, history, cancellation while holding a drive, interrupted sessions, simulated STOP, false-negative validation, disabled bays and ambiguous prompts. It also checks narrow-screen navigation, image export, light theme, browser errors, external requests and WebSocket creation. These tests validate the frontend simulation only.

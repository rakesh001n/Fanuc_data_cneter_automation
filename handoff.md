# Developer handoff · FANUC Datacenter Automation

**Status: 1 January 2027.** `/live` remains the live monitoring/control surface. `/demo/inspection` now uses the ROS coordinator and live status-light detector. `/demo/maintenance` uses ROS/rosbridge only and fails closed when prerequisites are unavailable.

## What changed and what works

| Area | Current behavior and evidence |
|---|---|
| Survey startup | [Automation launch](src/datacenter_task_manager/launch/maintenance_automation.launch.py) starts Gazebo and MoveIt on simulation time. The [coordinator](src/datacenter_task_manager/datacenter_task_manager/maintenance_coordinator.py) checks parking and verifies the four rack meshes in MoveIt before requesting motion. An isolated Gazebo run reached `perception_pose` and confirmed marker 209 after arrival. |
| Dashboard | The frontend lives in [`src/dashboard/frontend/`](src/dashboard/frontend/README.md). The camera panels use ROS JPEGs, including the `/demo` overview. The HDD panel on `/live` calls ROS only for explicit operator actions and polls job status. `COLCON_IGNORE` keeps the frontend out of ROS package builds. **14 browser tests** pass. |
| Live monitoring | The [bridge](src/dashboard/monitor/bridge.py) exposes two loopback GET endpoints: `/monitor-api/status` for detector, camera and HDD observations, and image-free `/monitor-api/robot` for joint history and tool TF. Neither endpoint sends robot commands; `rosbridge_server` is not required. |
| Robot visualization and MoveIt control | `/demo/robot` displays the exported CRX and static Rack 3 models, measured `/joint_states`, history, and `base_link → grasp_tcp`. Named poses and six sliders preview locally; only **Send to Gazebo** publishes a rosbridge command. The Python gateway validates targets, checks rack geometry and calls MoveIt's `/move_action`. Browser and ROS package tests pass; a complete Gazebo dashboard-command acceptance run is still needed. |
| Inspection jobs | `/demo/inspection` selects Rack 3 / Server 1–4 through `/dashboard/inspection/select`, then calls `/dashboard/inspection/start`. The coordinator moves with MoveIt and waits for fresh `/status_lights/detections`; the UI displays the ROS inspection ID, marker, timestamp, readings and matched RGB ROI evidence. |
| HDD jobs | The coordinator plans, awaits approval, verifies withdrawal and `EJECTED`, then grasps, places and retreats. `/demo/maintenance` calls ROS Prepare/Approve/Cancel/Get Status only; it does not advance browser-local task stages. Bay 17 has standalone evidence through `PLACED → RETREAT → COMPLETE`; two-bay dashboard acceptance remains outstanding. |

## Read-only phase: acceptance results

The default dashboard (`/`, alias `/live`) includes inspection, HDD and robot telemetry. The inspection page retains individual Rack/Server selection; the fault page's browser scenario is explicitly labelled mock and is separate from inspection. In a terminal-started survey, Chromium showed `rack_3_server_2`, **DETECTED 209**, and a decoded 640×480 image. Stopping the survey produced **STALE**; stopping the bridge produced **DISCONNECTED**.

A separate terminal-started HDD scene showed bay 1 `LATCHED`, contact `CLEAR`, 0 N, live joint positions and an annotated HDD image. Separate ROS test messages exercised `PLACED → RETREAT → COMPLETE` and stale-stage history; these are not evidence of a complete removal cycle. The frontend build and **14/14** browser tests pass. The browser suite covers live-frame rendering and stale-frame handling, local pose previews, explicit ROS commands and model loading.

## Repeat the survey acceptance test

Use the existing built Humble workspace, local detector weights and RF-DETR environment described in the [README setup](README.md#terminal-setup-for-both-workflows). Start each block in a **separate terminal** on the same machine and ROS domain.

**1. Start one parked survey in Gazebo.** Stop older copies of the scene or MoveIt first. The automation launch loads the collision scene; manually opening RViz does not replace that step.

```bash
cd ~/Datacenter_ws
source /opt/ros/humble/setup.bash
if [ -f .amr_install/setup.bash ]; then source .amr_install/setup.bash; fi
source install/setup.bash
ros2 launch datacenter_task_manager maintenance_automation.launch.py execute:=true
```

`execute:=true` moves the simulated arm and starts the status detector. Omitting it is a plan-only check: no movement or scan is expected. Look for `Confirmed rack_3_server_2, ArUco 209 after arrival`.

**2. Start the read-only bridge.**

```bash
cd ~/Datacenter_ws
source /opt/ros/humble/setup.bash
/usr/bin/python3 src/dashboard/monitor/bridge.py
```

**3. Start the frontend and open `/live`.**

```bash
cd ~/Datacenter_ws/src/dashboard/frontend
npm install
npm run dev
```

Open the printed local URL (normally `http://127.0.0.1:5173/`). Select `rack_3_server_2`. Record the **detected** ID, ROS capture stamp and matched image, not just the expected ID in the selector. Stop the survey launch while leaving the bridge and browser running. After five seconds without a new capture plus a browser polling interval, expect **STALE**, no current readings and no current image. If the bridge itself stops, expect **DISCONNECTED** instead.

If no report arrives, check `ros2 topic echo /status_lights/detections --once` in the detector's ROS environment. If ROS has reports but the browser does not, inspect `http://127.0.0.1:8765/monitor-api/status` and verify the domain, simulation clock and frontend proxy. A report without a matching image is intentionally displayed without camera evidence.

## Run the HDD dashboard backend

Stop other copies of the scene and MoveIt, and source the Humble/workspace environment in every ROS terminal as shown above. Rebuild the two packages to generate the new service type and install the coordinator:

```bash
colcon build --packages-select datacenter_server_control datacenter_task_manager
source install/setup.bash
```

In the simulation terminal, use the detector environment and the **same bay ID that worked in the terminal workflow**:

```bash
source ~/.venv-bay-rfdetr/bin/activate
export RFDETR_WEIGHTS="$PWD/src/datacenter_vision_control/datacenter_vision_control/models/weights.pt"
ros2 launch datacenter_task_manager maintenance_automation.launch.py \
  dashboard_hdd:=true hdd_bay_id:=1
```

`dashboard_hdd:=true` runs the HDD scene, detector, `vision_coord`, MoveIt and the idle coordinator. In this mode the launch skips the inspection move and the manual dashboard MoveIt gateway. Do not run the standalone motion commands against the same simulation. The selected bay is an **ArUco ID**: on Rack 3, bay ID **1** is Server 4 / Drive 5; Server 2 / Drive 1 is bay ID **17**. Use the same ID for all commands and pass `--ros-args -p bay_id:=<id>` to `src/dashboard/monitor/bridge.py` if using a bay other than its default of 1.

In another sourced terminal, start `ros2 launch rosbridge_server rosbridge_websocket_launch.xml address:=127.0.0.1` for local browser access. A ROS CLI smoke test works without rosbridge:

```bash
ros2 service call /dashboard/hdd/get_status std_srvs/srv/Trigger '{}'
ros2 service call /dashboard/hdd/prepare datacenter_server_control/srv/HddDashboardCommand \
  "{bay_id: 1, job_id: ''}"
```

Copy the returned `job_id`. Wait for `AWAITING_APPROVAL` and review `/display_planned_path` in RViz. No arm motion is requested until approval. **The approve call below starts simulated arm motion.**

```bash
ros2 service call /dashboard/hdd/approve datacenter_server_control/srv/HddDashboardCommand \
  "{bay_id: 1, job_id: '<returned job ID>'}"
# To stop the same active job, call:
ros2 service call /dashboard/hdd/cancel datacenter_server_control/srv/HddDashboardCommand \
  "{bay_id: 1, job_id: '<returned job ID>'}"
```

For the browser, call these same services through `roslib`. Poll `get_status` on load or reconnect; its `message` is JSON with `bay_id`, `job_id`, `state`, `stage`, `message`, `bay_ready` and `can_prepare`. Every approval or cancellation must echo the bay and job ID of the displayed plan. `/dashboard/hdd/status` publishes the same JSON, and `/hdd_task/state` publishes plain-text stages for the read-only monitor. `PLACED` confirms release; `COMPLETE` confirms retreat. A cancellation acknowledgement means **requested**. Any interruption after approval ends in `RECOVERY_REQUIRED`; inspect the arm, gripper and drive before restarting the simulation. The backend does not automatically release, reset or retry.

Both ROS packages build, and 34 task-manager tests plus 14 browser tests pass. An earlier bay-1 browser attempt logged `Detections: 0` and ended with `No three fresh stable observations`; check the initial wrist view and `/bay/id_1/{target,inward}` before retrying. Bay 17 later reached `GRASPED → PLACED → RETREAT → COMPLETE` in a standalone run; fresh two-bay dashboard acceptance is still required.

MoveIt also reported that `occupancy_map_monitor/DepthImageOctomapUpdater` was unavailable. The inspection launch loaded the static rack collision geometry, but depth-based OctoMap updates could not be verified.

In a separate isolated browser run, the detector initially reported **Power GREEN** for Rack 3 / Server 2, marker **209**. Gazebo acknowledged the dashboard's request to turn Power red. Fresh camera images and reports continued, but Power was not observed in the final report and no Power RED reading was recorded in that run. The detector logged a red Memory classification even though the test targeted Power. Treat this as a detector result mismatch and reproduce with capture-matched RGB regions before attributing a fault to Memory.

## Where to pick up

1. **Inspection acceptance:** run the integrated job with Power red on server 209, then missing-marker and stale-report cases. Record the ROS inspection ID, target, marker, timestamp, result and matched frame.
2. **HDD Gazebo acceptance:** run the real maintenance tab in two fresh isolated worlds, including a non-default bay. Verify `perception_pose`, approval, `EJECTED`, `GRASPED`, `PLACED`, `COMPLETE`, wrong bay, expired approval, duplicate commands and cancellation during motion.
3. **MoveIt dashboard acceptance:** start `maintenance_automation.launch.py execute:=false dashboard_control:=true`, then start rosbridge. Verify Home, `perception_pose`, and slider targets preview without sending; verify one deliberate **Send to Gazebo** moves through MoveIt and finishes only after measured `/joint_states` confirm the target. Test unavailable MoveIt, missing rack geometry, stale feedback, out-of-limit joints, duplicate IDs, concurrent commands, and disconnect/no-replay.

## Explicit dashboard-to-ROS command boundary

- The observation bridge remains read-only. The HDD panel on `/live` uses rosbridge for Prepare, Approve and Cancel; page load and reconnect only read the current job.
- `/demo/robot` publishes one JSON `std_msgs/msg/String` command on `/dashboard/move_arm/command` only after **Send to Gazebo**. The gateway publishes correlated status on `/dashboard/move_arm/status`. Preset selection and slider movement never publish.
- `/demo/faults` uses a separate explicit **Apply to Gazebo** call for `/fault_sim/set_indicator`. Existing **Inject Fault** and Reset controls remain browser-local mock operations.
- These ROS actions need rosbridge. Do not expose port 9090 beyond a trusted local network. No automatic replay on reconnect.
- **Operational hazard:** multiple Gazebo/vision stacks in the same ROS domain cause duplicate publishers and image loss. Stop stale launches before acceptance; use separate ROS domains and ports for isolated tests. The maintenance UI has no mock fallback.

The [task checklist](remaining-project-tasks.md) tracks remaining work. Keep separate evidence for browser tests, ROS-message tests and live Gazebo acceptance runs.

# Developer handoff · FANUC Datacenter Automation

**Status: 30 December 2026.** The default Live interface is **read-only**. Explicit dashboard-to-ROS actions are isolated under `/demo`: indicator fault injection and the MoveIt arm-target control. The longer-term goal remains repeatable inspection and HDD maintenance jobs against a known rack with evidence-bearing outcomes.

## What changed and what works

| Area | Current behavior and evidence |
|---|---|
| Survey startup | [Automation launch](src/datacenter_task_manager/launch/maintenance_automation.launch.py) starts Gazebo and MoveIt on simulation time. The [coordinator](src/datacenter_task_manager/datacenter_task_manager/maintenance_coordinator.py) checks parking and verifies the four rack meshes in MoveIt before requesting motion. An isolated Gazebo run reached `perception_pose` and confirmed marker 209 after arrival. |
| Dashboard | The frontend lives in [`src/dashboard/frontend/`](src/dashboard/frontend/README.md). `/` and `/live` are read-only. Explicit ROS actions are under `/demo`; mock controls remain local. `COLCON_IGNORE` keeps the frontend out of ROS package builds. **11 browser tests** pass. |
| Live monitoring | The [bridge](src/dashboard/monitor/bridge.py) exposes two loopback GET endpoints: `/monitor-api/status` for detector, camera and HDD observations, and image-free `/monitor-api/robot` for joint history and tool TF. Neither endpoint sends robot commands; `rosbridge_server` is not required. |
| Robot visualization and MoveIt control | `/demo/robot` displays the exported CRX and static Rack 3 models, measured `/joint_states`, history, and `base_link → grasp_tcp`. Named poses and six sliders preview locally; only **Send to Gazebo** publishes a rosbridge command. The Python gateway validates targets, checks rack geometry and calls MoveIt's `/move_action`. Browser and ROS package tests pass; a complete Gazebo dashboard-command acceptance run is still needed. |
| Inspection jobs | [StatusInspection.run()](src/datacenter_task_manager/datacenter_task_manager/status_inspection.py) checks close-up alignment, but a single survey → alignment → evidence-bearing job is not yet implemented. [`maintenance_jobs.py`](src/datacenter_task_manager/datacenter_task_manager/maintenance_jobs.py) contains guidance, not an executable job coordinator. |
| HDD jobs | [Prepress](src/datacenter_task_manager/datacenter_task_manager/prepress.py) and [grasp](src/datacenter_task_manager/datacenter_task_manager/grasp.py) run separately. Existing Gazebo evidence covers ejection, extraction, placement and retreat in stages; mock dashboard completion is not evidence of a single coordinated ROS job. |

## Read-only phase: acceptance results

The default dashboard (`/`, alias `/live`) now includes inspection, HDD and robot telemetry. Mock workflows live under `/demo`. In a terminal-started survey, Chromium showed `rack_3_server_2`, **DETECTED 209**, and a decoded 640×480 image (ROS capture `34.129000000`, `wrist_camera_optical`). Stopping the survey produced **STALE** with no current readings or image; stopping the bridge produced **DISCONNECTED**.

A separate terminal-started HDD scene showed bay 1 `LATCHED`, contact `CLEAR`, 0 N, live joint positions and an annotated HDD image. Separate ROS test messages exercised `PLACED → RETREAT → COMPLETE` and stale-stage history; these are not evidence of a complete removal cycle. Browser tests cover monitored data, local pose previews, explicit rosbridge command emission, and model loading. Frontend build and **11/11** browser tests pass; the task-manager package has **19/19** passing tests. These checks do not replace a live Gazebo arm-motion run.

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

## Where to pick up after that test

1. **Inspection report:** after alignment, record ROS time and wait for a newer report for the requested server **and** marker. Test with red Power on server 209, then with missing/stale evidence. Return the job ID, readings, timestamp and matching frame.
2. **HDD coordination:** keep the human drive number, marker and active simulator bay distinct. For the dashboard example, drive 1 on rack 3/server 2 maps to **HDD marker 17**, not bay ID 1. Chain approval → verified ejection and retraction → grasp → placement → retreat. See the [standalone HDD runbook](RUN_COMMANDS_FROM_TERMINAL.txt) for the existing stage interfaces.
3. **MoveIt dashboard acceptance:** start `maintenance_automation.launch.py execute:=false dashboard_control:=true`, then start rosbridge. Verify Home, `perception_pose`, and slider targets preview without sending; verify one deliberate **Send to Gazebo** moves through MoveIt and finishes only after measured `/joint_states` confirm the target. Test unavailable MoveIt, missing rack geometry, stale feedback, out-of-limit joints, duplicate IDs, concurrent commands, and disconnect/no-replay.

## Explicit dashboard-to-ROS command boundary

- Live monitoring and the ROS observation bridge remain read-only.
- `/demo/robot` publishes one JSON `std_msgs/msg/String` command on `/dashboard/move_arm/command` only after **Send to Gazebo**. The gateway publishes correlated status on `/dashboard/move_arm/status`. Preset selection and slider movement never publish.
- `/demo/faults` uses a separate explicit **Apply to Gazebo** call for `/fault_sim/set_indicator`. Existing **Inject Fault** and Reset controls remain browser-local mock operations.
- Both ROS actions need rosbridge. Do not expose port 9090 beyond a trusted local network. No automatic replay on reconnect.

The [task checklist](remaining-project-tasks.md) tracks remaining work. Keep separate evidence for browser tests, ROS-message tests and live Gazebo acceptance runs.

# Proposal: Prompt-Controlled Datacenter Maintenance Dashboard

**Scope:** ROS 2 Humble and Gazebo simulation in `Datacenter_ws`  
**Decision requested:** Build a dashboard for two operations: inspecting a server’s status indicators and removing a selected HDD to the AMR deck. Deliver inspection first, then enable removal for one configured drive.

## Operator experience

| Operator types | Dashboard response |
|---|---|
| “Check the lights on rack 3, server 2.” | Identifies the chassis, moves the wrist camera to the inspection pose, and returns a timestamped image and per-indicator readings. |
| “Remove drive 1 from rack 3, server 2.” | Displays the resolved drive and asks for approval. If that drive is configured for removal, the robot presses, ejects, grasps, extracts, places the drive on the deck, and retreats. |
| “Remove the bad disk.” | Asks which rack, server, and drive to service. A chassis indicator alone does not identify a failed drive. |

## Integration design

1. **Start the simulation once.** A proposed `maintenance_bringup.launch.py` starts the shared scene, controllers, MoveIt, vision nodes, and an idle maintenance coordinator. Reuse the scene’s HDD detector; load the status detector with its own weights and interpreter. The existing `hdd_demo.launch.py` starts `service_hdd` immediately, so it is unsuitable as dashboard startup.
2. **Translate the prompt into a typed request.** A web backend (FastAPI) accepts operations such as `{"operation":"remove_hdd","rack":3,"server":2,"drive":1}`. Begin with two intent patterns. A language model can later interpret freer wording through the same schema. The backend validates the operation and target; prompt text never becomes a shell command.
3. **Resolve the target from the project’s marker definitions.** For example, rack 3, server 2, front-panel drive 1 maps to chassis marker **209** and HDD marker **17** (`slot_01_bay_1`). The displayed drive number is not the ROS `bay_id`. Because the press demo configures one active bay at scene creation, the dashboard must check the resolved drive against the active scene before offering approval.
4. **Execute through ROS 2 actions.** Add `InspectStatus` and `RemoveHdd` action interfaces backed by the existing task routines. One coordinator owns the arm, accepts one motion job at a time, and publishes feedback and a terminal result. Keep the current terminal entry points for debugging.
5. **Stream evidence to the browser.** Use a WebSocket for job updates. Show the requested target, active stage, annotated camera view, result, and any reason for stopping. Store job IDs and events so reconnecting returns the existing job and resubmitting the same request cannot repeat a press.

## Workflow 1: Inspect status indicators

Use `StatusInspection.run()` in `src/datacenter_task_manager/datacenter_task_manager/status_inspection.py` to locate the chassis marker, plan a 250 mm camera standoff, and verify alignment after motion. It already checks a 15 mm positional tolerance and a 5° facing tolerance. Alignment verifies the camera pose, not server health.

After alignment, collect a fresh `/status_lights/detections` report for the same chassis from `src/datacenter_vision_control/datacenter_vision_control/status_light_detector.py`. Return the readings with the corresponding `/status_lights/annotated` image. Distinguish an ambiguous color (*unknown*) from a missing indicator (*not observed*). If the marker is out of view or no fresh report arrives, end the job as *inconclusive* and state why.

## Workflow 2: Remove an HDD

Reuse `prepress.py` and `grasp.py` in `src/datacenter_task_manager/datacenter_task_manager/`, following `RUN_COMMANDS_FROM_TERMINAL.txt`.

| Stage | Condition to proceed |
|---|---|
| Resolve and approve | Show rack, server, front-panel drive, and active bay. Replace terminal `PRESS <bay_id>` input with approval tied to that job and target. |
| Approach, press, and retract | Preserve the existing clearance, contact, motion-stop, and bay-state checks. Start grasp only after fresh `EJECTED` feedback from the selected bay and successful completion of prepress. |
| Grasp, extract, and place | Stream `/hdd_grasp/state` and selected-bay feedback. Report `PLACED` when the drive is released; report `COMPLETE` only after retreat. |
| Cancel or recover | Send cancellation to the active stage and report whether motion stopped. If the drive is held or state is uncertain, require recovery. Do not automatically reset the bay, open the gripper, or restart the job. |

## Delivery and acceptance

| Milestone | Acceptance check |
|---|---|
| 1. Read-only dashboard | One launch starts the stack idle. The browser shows controller and camera readiness, active bay, images, and state. Refreshing the page causes no motion. |
| 2. Prompt-driven inspection | Use `RUN_STATUS_INSPECTION.txt` to set simulated Power red. A prompt returns **Power unhealthy** for the correct server with fresh image evidence. Missing markers or stale reports do not produce a healthy result. |
| 3. Confirmed single-bay removal | One approved request produces one removal. Observe `EJECTED`, placement, and retreat. Test a wrong target, a duplicate submission, cancellation, and a browser reconnect. |
| 4. Broader coverage | Add target bays only after repeated end-to-end simulation cycles. Broaden prompt phrasing without changing the execution interface. |

**First release boundary:** The arm operates from the configured maintenance scene. Inspection needs a visible chassis marker; HDD removal needs a configured, reachable bay. Autonomous rack-to-rack navigation and physical hardware deployment are outside this proposal. The project README records simulated bay-1 placement and retreat, but repeatability across bays remains to be demonstrated.

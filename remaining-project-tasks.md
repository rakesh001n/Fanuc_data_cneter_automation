# Datacenter maintenance task tracker

Checked items are implemented or tested **at the level described**. A mock workflow, a bridge test with ROS messages, and a full Gazebo run are different results. `/live` remains read-only; explicit ROS actions are isolated under `/demo`. See the [handoff](handoff.md) for evidence and runbooks.

## 1. Read-only monitoring

- [x] Separate mock controls from the live monitoring page; keep prompts and STOP out of Live.
- [x] Read `/status_lights/detections`; display the selected server, observed marker, capture time and indicator readings.
- [x] Show `/status_lights/annotated` only when stamp, frame and image dimensions match the report.
- [x] Distinguish disconnected, waiting, stale, unknown color and not observed. Withhold stale readings instead of showing old green lights as current.
- [x] Test the bridge with timestamped ROS messages; pass **11 browser tests**, including four-chassis target selection, independent stale handling, robot samples, local MoveIt preview and explicit command emission.
- [x] Confirmed `rack_3_server_2`, detected marker **209**, and its matched 640×480 annotated frame in `/live` during the Gazebo survey. Stopping the survey cleared readings and image as **STALE**; stopping the bridge showed **DISCONNECTED**.
- [x] Make live monitoring the home page and move simulated workflows to `/demo`. In a terminal-started Gazebo HDD scene, observed bay 1 `LATCHED`, `CLEAR`, 0 N, an annotated HDD frame and joint positions. Separate ROS message tests verified stage order and expiry; these did not execute a removal cycle.
- [x] Keep the shared sidebar visible on live pages. Robot Monitoring uses measured `/joint_states`, plots ROS-time position history, and reports `base_link → grasp_tcp` TF. Browser fixtures verify updates and navigation.
- [x] Display live wrist RGB, detector annotations, depth and indicator crops from capture-matched RGB; replace the static arm schematic with the Gazebo URDF in Three.js.
- [x] Make all four chassis in Rack 3 selectable in the Live target dropdown. Display `NO CURRENT TARGET` when a selected chassis is not in the current detector report; only server 2 has prior live acceptance evidence.

## 2. End-to-end status inspection

- [x] Verify the parked rack position and MoveIt collision scene, execute `perception_pose`, and confirm marker 209 after arrival in Gazebo.
- [x] Implement standalone 250 mm wrist-camera alignment and detector classification. Gazebo has produced a red Power reading for this chassis.
- [ ] Chain survey, marker acquisition and close-up alignment into one inspection job.
- [ ] After alignment, return job ID, target, capture timestamp, component readings and matched evidence. Treat a red light as a finding and absent or stale evidence as inconclusive.
- [ ] Run that job with Power set red; repeat with the marker missing and with a stale report. Verify the **job result**, not just the detector topic.

## 3. HDD removal

- [x] In the mock UI, resolve rack 3 / server 2 / drive 1 to chassis **209**, HDD marker **17**, slot `slot_01_bay_1`; require approval and simulate placement, retreat and recovery.
- [x] Provide standalone Gazebo prepress and post-ejection grasp routines. Extraction, placement and retreat have been observed in the existing bay-1 tests.
- [ ] In the ROS job, verify the requested drive matches the active Gazebo bay; bind explicit approval to that job and target and allow one motion job at a time.
- [ ] Start grasp only after successful tool retraction and confirmed `EJECTED` feedback for that bay. Report release as `PLACED` and success only after retreat.
- [ ] Confirm cancellation at each stage. If a drive is held or motion stop is unconfirmed, require recovery without automatic release or reset.
- [ ] Measure repeatability of the full removal cycle; test wrong bay, stale feedback, force-limit abort and cancellation while holding.

## 4. Visualization, reporting and handover

- [x] Document startup order, dashboard location, read-only interface and current test results.
- [x] Replace the schematic with a Three.js Gazebo URDF view. Verified mesh loading, orbit and changed rendered pose after a changed joint sample. Gazebo supplied joint feedback, RGB, depth and detector observations; browser fixtures verify the live robot view and history.
- [x] Add Home and `perception_pose` presets plus six joint sliders as local previews. Export and render the CRX and static four-chassis Rack 3 models. Browser tests verify preview changes do not open rosbridge.
- [x] Add **Send to Gazebo** as the sole arm-preview command action. It publishes a correlated JSON command via rosbridge; the Python gateway validates the request and submits a collision-checked MoveIt goal. Frontend build and browser tests pass; `datacenter_task_manager` builds and its 19 tests pass.
- [ ] **Gazebo acceptance required:** verify named pose and slider moves, final measured feedback, and failure/no-replay behavior with the dashboard gateway and rosbridge running. Code/package tests do not demonstrate actual motion.
- [ ] Publish real job progress and outcomes to the read-only monitor. Document report fields, recovery procedure and measured end-to-end Gazebo results.
- [x] Add explicit **Apply to Gazebo** fault-indicator service call through rosbridge; retain browser-only Inject/Reset mock behavior. User reported the Gazebo fault action working after starting rosbridge.
- [ ] **Future, separately authorized — robot-job submission:** add dashboard submission only after the ROS coordinator has approval, idempotency and recovery gates. Verify duplicate rejection and reconnect without replay. Live monitoring does not require this.

## 5. Perception validation and research

- [ ] Record RGB-D frames across camera poses, rack positions and lighting; include occlusion and hard-negative examples.
- [ ] Measure status-light and HDD detector accuracy on held-out slots/scenes.
- [ ] Complete and validate timestamped depth fusion and confidence/TF/stale-target gates for the integrated HDD job.
- [ ] Measure detection latency, end-to-end task success, recovery behavior and repeatability; record failure reasons.
- [ ] Evaluate detector robustness to lighting, pose, occlusion and depth noise; compare inference backends only if latency warrants it.
- [ ] Future scope: HDD insertion, cable/RAM tasks, autonomous docking and supervised physical-robot safety validation.

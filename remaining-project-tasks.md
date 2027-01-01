# Datacenter maintenance task tracker

Checked items are implemented or tested **at the level described**. A mock workflow, a bridge test with ROS messages, and a full Gazebo run are different results. `/live` has explicit HDD controls; the observation bridge is read-only. See the [handoff](handoff.md) for evidence and runbooks.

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
- [x] Chain survey, marker acquisition and close-up alignment into one ROS inspection job. Server Inspection selects Rack 3 / Server 1–4 through ROS, then the coordinator moves with MoveIt and waits for fresh detector evidence.
- [x] Return the ROS inspection ID, selected target, marker, capture timestamp, component readings and matched RGB/ROI evidence. Treat a red light as a finding and absent or stale evidence as inconclusive.
- [ ] Run that job with Power set red; repeat with the marker missing and with a stale report. Verify the **job result**, not just the detector topic.
- [ ] Diagnose the live Power fault mismatch: Gazebo acknowledged the browser's Power injection for chassis 209, but the detector did not report Power red and logged a red Memory classification.

## 3. HDD removal

- [x] Resolve rack 3 / server 2 / drive 1 to chassis **209**, HDD marker **17**, slot `slot_01_bay_1`; require approval and display ROS placement, retreat and recovery.
- [x] Provide standalone Gazebo prepress and post-ejection grasp routines. The operator confirmed terminal removal is working; see the [bay-1 runbook](RUN_COMMANDS_FROM_TERMINAL.txt).
- [x] Implement one idle ROS coordinator with rosbridge-compatible Prepare/Approve/Cancel/Get Status services. Reject wrong bay, stale job IDs and concurrent prepares. Opt-in HDD mode runs the detector and coordinates while suppressing the inspection move and manual MoveIt gateway.
- [x] In the coordinator, wait for prepress to verify withdrawal and `EJECTED` before starting grasp. Publish `PLACED` on release and `COMPLETE` after retreat. After an interruption following approval, require operator recovery.
- [x] Verify idle HDD-mode startup in isolated Gazebo and exercise the rosbridge service flow with fixture motion stages. Both ROS packages built and 26 task-manager tests passed.
- [x] Connect a live dashboard panel to those services. Show the actual configured bay (bay ID 1 is Rack 3 / Server 4 / Drive 5; the demo's Server 2 / Drive 1 is bay ID 17). Load job state on refresh without issuing a command.
- [ ] Restore stable bay 1 vision from the startup wrist pose. Bay 17 has stable post-ejection RGB-D localization; bay 1 has not completed the full dashboard cycle.
- [ ] Confirm cancellation at each stage. If a drive is held or motion stop is unconfirmed, require recovery without automatic release or reset.
- [ ] Run the full removal through the dashboard and rosbridge in Gazebo. Measure repeatability and test wrong bay, stale feedback, expired approvals, duplicate commands, force-limit abort and cancellation while holding.
- [x] `/demo/maintenance` now uses ROS/rosbridge. Verified **Start Removal → measured perception pose → AWAITING_APPROVAL → Approve → EJECTED** for bay 17 in an isolated Gazebo world. The first run then stopped at `LOCALIZE_HDD`: the ejected tag was outside the wrist image. A further 90 mm checked axial retreat brought tag 17 back into view and produced three stable RGB-D observations. This partial run is not evidence of end-to-end placement.
- [ ] Add/complete Playwright + isolated Gazebo acceptance for the maintenance-tab button: select a non-default bay, verify `perception_pose`, approve the real plan, and confirm `EJECTED`, `GRASPED`, `PLACED`, then `COMPLETE`. Repeat with a second bay.
- [x] Remove the browser-local Start Removal fallback. The UI fails closed when rosbridge, coordinator or RGB-D prerequisites are unavailable.

## 4. Visualization, reporting and handover

- [x] Document startup order, dashboard location, read-only interface and current test results.
- [x] Replace the schematic with a Three.js Gazebo URDF view. Verified mesh loading, orbit and changed rendered pose after a changed joint sample. Gazebo supplied joint feedback, RGB, depth and detector observations; browser fixtures verify the live robot view and history.
- [x] Replace the stock camera image and fabricated overlays on the overview with ROS camera frames. Verify decoding in Playwright MCP and stale-feed handling in the browser suite.
- [x] Add Home and `perception_pose` presets plus six joint sliders as local previews. Export and render the CRX and static four-chassis Rack 3 models. Browser tests verify preview changes do not open rosbridge.
- [x] Add **Send to Gazebo** as the sole arm-preview command action. It publishes a correlated JSON command via rosbridge; the Python gateway validates the request and submits a collision-checked MoveIt goal. Frontend build and browser tests pass; `datacenter_task_manager` builds and its 19 tests pass.
- [ ] **Gazebo acceptance required:** verify named pose and slider moves, final measured feedback, and failure/no-replay behavior with the dashboard gateway and rosbridge running. Code/package tests do not demonstrate actual motion.
- [x] Publish HDD coordinator stages on `/hdd_task/state` for the read-only monitor; document the status fields and recovery procedure in the handoff.
- [ ] Record end-to-end dashboard Gazebo results for two fresh bays and add evidence-bearing inspection job outcomes.
- [x] Add explicit **Apply to Gazebo** fault-indicator service call through rosbridge; retain browser-only Inject/Reset mock behavior. User reported the Gazebo fault action working after starting rosbridge.
- [ ] **Future — additional robot jobs:** design submission, approval and recovery for jobs beyond the single-bay HDD workflow.

## 5. Perception validation and research

- [ ] Record RGB-D frames across camera poses, rack positions and lighting; include occlusion and hard-negative examples.
- [ ] Measure status-light and HDD detector accuracy on held-out slots/scenes.
- [ ] Complete and validate timestamped depth fusion and confidence/TF/stale-target gates for the integrated HDD job.
- [ ] Measure detection latency, end-to-end task success, recovery behavior and repeatability; record failure reasons.
- [ ] Evaluate detector robustness to lighting, pose, occlusion and depth noise; compare inference backends only if latency warrants it.
- [ ] Future scope: HDD insertion, cable/RAM tasks, autonomous docking and supervised physical-robot safety validation.

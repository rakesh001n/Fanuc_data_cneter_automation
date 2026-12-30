# Future Data Center — Vision-Guided Maintenance Robot

> Server maintenance in Gazebo with a wrist RGB-D camera, RF-DETR detection and MoveIt arm planning.

**What works in Gazebo (ROS 2 Humble):** The FANUC CRX-3iA can press a selected HDD bay’s release button, grasp the ejected drive, extract it and place it on the AMR deck. A separate inspection workflow identifies a server by its chassis marker, plans a wrist-camera view 250 mm from that marker, and reports which visible panel indicators are red or green.

**Commands:** [Run status-light inspection](#run-status-light-inspection) · [Run HDD removal and deck placement](#run-hdd-removal-and-deck-placement).

**Start here:** [Developer handoff and live-monitor runbook](handoff.md) · [Remaining project tasks](remaining-project-tasks.md) · [Dashboard setup](src/dashboard/frontend/README.md).

### Automation and dashboard checklist

- [x] Start a parked Gazebo survey with MoveIt on simulation time, verify the four rack collision meshes, reach `arm/perception_pose`, and identify chassis marker **209** from a post-arrival frame.
- [x] Build the eight-page mock dashboard, including prompt-driven inspection, approval-gated HDD removal, history and simulated recovery.
- [x] Add a separate **Live monitor** that reads detector reports and capture-matched annotated images. Its bridge has no robot command interface. The frontend build and eight browser tests passed after relocation to `src/dashboard/`.
- [x] Run the standalone 250 mm camera alignment routine and individual HDD prepress and grasp routines in Gazebo.
- [x] Open `/` or `/live` for read-only inspection, HDD and joint telemetry (`/demo` for mock controls). Verified Gazebo → bridge → browser: marker 209 and its matched image, then stale and disconnected states. The HDD scene separately showed bay 1 feedback and the annotated HDD camera.
- [ ] Connect survey and close-up inspection into one job that returns fresh readings and matching evidence; coordinate HDD removal and recovery as a separate job.
- [x] Display the simulation URDF and joint feedback in the Three.js manipulator view; see the [asset export and dashboard setup](src/dashboard/frontend/README.md).
- [x] Show the measured joint values and ROS-time position history from `/joint_states`, plus the `base_link → grasp_tcp` TF; retain the navigation sidebar in the read-only shell.

### Current Implementation Status

Completed so far:

- Shared AMR/server Gazebo maintenance scene with MoveIt control.
- Stationary-base TF setup for the maintenance scene.
- Simplified HDD bay ejection and post-ejection fallback behavior.
- HDD service state machine with button pressing and ejection states.
- Simulated button force feedback on `/bay/press_force` using `geometry_msgs/msg/WrenchStamped`.
- Button force-limit safety gate with a configurable 5.0 N demo limit.
- `datacenter_vision_control` publishes annotated RF-DETR images on `/bay/annotated` with `HDD` and `HDD_BTN` labels.
- A second RF-DETR model detects seven panel symbols: `Data`, `Health`, `Memory`, `PCIE`, `Power`, `Status-light-indication` and `Temp`. The node uses `DICT_6X6_250` chassis markers (IDs 200–219) and panel geometry to associate boxes with servers. Ambiguous detections remain unassigned.
- The status detector measures HSV color on the original image crops. `/status_lights/detections` groups `healthy` (green), `unhealthy` (red) and `unknown` readings by server. A missing symbol is not evidence of a fault; indicator readings do not trigger HDD removal.

Validated so far:

- `datacenter_amr_description`, `datacenter_task_manager` and `datacenter_vision_control` build successfully with `colcon`.
- The earlier demo validation reached button press, release and ejection states.
- Live Gazebo runs verified extraction from bay 1, placement on the AMR deck and upward retreat. Placement and retreat were verified in two stages; the faster speed defaults below have not been validated in a full live cycle.
- The live Gazebo wrist-camera test showed **six or more detections in a frame**. This count includes both drives and buttons. It varies with the camera pose.
- In a Gazebo status-light run, the detector identified `rack_3_server_2` (marker 209) and reported its simulated red `Power` indicator as `unhealthy` across successive frames.

Still pending runtime validation:

- Force-limit abort behavior during a live press.
- Repeatability of the complete removal and placement sequence across bays.
- Detection accuracy on held-out rack slots and camera poses.

### Terminal setup for both workflows

Gazebo maintenance uses `/clock` by default, including standalone `move_group.launch.py`, `moveit_rviz.launch.py`, the vision and inspection/HDD executables, and the dashboard bridge. You can omit `use_sim_time:=true` in the examples. For wall-clock sources use `use_sim_time:=false` on the MoveIt launch commands or `--ros-args -p use_sim_time:=false` on ROS executables. The standalone mock MoveIt demo defaults to wall time because it has no `/clock` publisher.

These commands assume a built ROS 2 Humble workspace. For a new machine, see the [build instructions](src/datacenter_amr_description/README.md#build-from-source-on-another-humble-machine). The local model files are not in Git: put `weights.pt` (HDD) and `weights_status_lights.pt` (panel symbols) in `src/datacenter_vision_control/datacenter_vision_control/models/` before building. The commands use `~/.venv-bay-rfdetr` for local inference.

Run this in **each new terminal**, then run the command for that terminal. Each demo needs only one maintenance scene and one MoveIt server.

```bash
cd ~/Datacenter_ws
source /opt/ros/humble/setup.bash
if [ -f .amr_install/setup.bash ]; then source .amr_install/setup.bash; fi
source install/setup.bash
```

### Run status-light inspection

These are the eight panes from [RUN_STATUS_INSPECTION.txt](RUN_STATUS_INSPECTION.txt). The target is `rack_3_server_2`. Keep the detector running and wait for marker **209** to appear in its report before executing the inspection.

```bash
# Left 1 — Gazebo scene and controllers (the scene also starts the HDD detector)
source ~/.venv-bay-rfdetr/bin/activate
export RFDETR_WEIGHTS="$PWD/src/datacenter_vision_control/datacenter_vision_control/models/weights.pt"
ros2 launch datacenter_amr_description maintenance_scene.launch.py rviz:=false

# Left 2 — MoveIt
ros2 launch datacenter_moveit_config move_group.launch.py

# Left 3 — status detector; the prefix selects the Python that has rfdetr
ros2 run --prefix "$HOME/.venv-bay-rfdetr/bin/python" datacenter_vision_control status_light_detector --ros-args \
  -p use_sim_time:=true -p target_server_id:=rack_3_server_2

# Left 4 — JSON reports; look for servers[].health_summary
ros2 topic echo /status_lights/detections --field data

# Right 1 — annotated wrist-camera image
ros2 run rqt_image_view rqt_image_view /status_lights/annotated

# Right 2 — MoveIt RViz
ros2 launch datacenter_moveit_config moveit_rviz.launch.py

# Right 3 — turn the simulated Power indicator red
ros2 service call /fault_sim/set_indicator datacenter_fault_interfaces/srv/SetIndicator \
  "{server_id: 'rack_3_server_2', indicator_id: 'power', color: {r: 1.0, g: 0.0, b: 0.0, a: 1.0}}"

# Right 4 — move the camera to the inspection pose (execute:=false for plan only)
ros2 run datacenter_task_manager status_inspection --ros-args \
  -p use_sim_time:=true -p target_server_id:=rack_3_server_2 -p execute:=true
```

The inspection node combines marker corners, time-matched camera calibration and TF2 to target the **camera optical center**, accounting for its offset from the gripper. After execution it checks a new marker observation against the requested position and facing direction.

### Run HDD removal and deck placement

Use the [HDD terminal guide](RUN_COMMANDS_FROM_TERMINAL.txt) workflow below. After the common setup, run `export BAY_ID=1` **in every HDD terminal** (shell variables are not shared). Use a separate terminal for each numbered command.

```bash
export BAY_ID=1

# 1 — Gazebo scene, controllers and local HDD detector
source ~/.venv-bay-rfdetr/bin/activate
export RFDETR_WEIGHTS="$PWD/src/datacenter_vision_control/datacenter_vision_control/models/weights.pt"
ros2 launch datacenter_amr_description maintenance_scene.launch.py \
  hdd_demo:=true gui:=true rviz:=false bay_id:=${BAY_ID}

# 2 — RGB-D coordinate conversion for the same bay
ros2 run datacenter_vision_control vision_coord --ros-args \
  -p use_sim_time:=true -p bay_id:=${BAY_ID}

# 3 — MoveIt
ros2 launch datacenter_moveit_config move_group.launch.py

# 4 — monitor contact
ros2 topic echo /bay/id_${BAY_ID}/contact_status

# 5 — MoveIt RViz
ros2 launch datacenter_moveit_config moveit_rviz.launch.py

# 6 — press and eject. When prompted, type PRESS 1 for bay 1.
ros2 run datacenter_task_manager hdd_prepress --ros-args \
  -p use_sim_time:=true -p bay_id:=${BAY_ID} -p press:=true -p execute:=true

# 7 — view HDD detections
ros2 run rqt_image_view rqt_image_view /bay/annotated

# 8 — check for EJECTED before starting the grasp
ros2 topic echo /bay/id_${BAY_ID}/state --once
ros2 run datacenter_task_manager hdd_grasp --ros-args \
  -p use_sim_time:=true -p bay_id:=${BAY_ID}
```

Watch `/hdd_grasp/state` for `GRASPED`, `EXTRACTED`, `LOWER_TO_AMR_DECK`, `PLACED`, then `COMPLETE`. On grasp, Gazebo removes the carrier rail before attaching the drive to the wrist. The arm moves above the deck, lowers the drive, opens the gripper and retreats straight up. `PLACED` confirms release; `COMPLETE` confirms retreat. Restarting `hdd_grasp` starts a new task at `WAIT_FOR_EJECTION`; it does not resume a held drive.

**Monitoring and recovery:** run individual commands as needed; each `echo` streams until Ctrl+C.

```bash
ros2 topic echo /hdd_task/state
ros2 topic echo /bay/id_${BAY_ID}/state
ros2 topic echo /bay/id_${BAY_ID}/target
ros2 topic echo /bay/id_${BAY_ID}/inward
ros2 topic echo /hdd_grasp/state
ros2 service call /hdd_grasp/cancel std_srvs/srv/Trigger '{}'
# Reset only after the robot and gripper are clear:
ros2 service call /bay/id_${BAY_ID}/reset std_srvs/srv/Trigger '{}'
```

**Alternative combined demo:** this starts Gazebo, MoveIt, vision and `service_hdd` together. Use it *instead of* terminals 1–3 and 6, not alongside them or as the post-ejection grasp command.

```bash
ros2 launch datacenter_task_manager hdd_demo.launch.py \
  gui:=false bay_id:=${BAY_ID} target_slot:=slot_01_bay_1
```

| `hdd_grasp` parameter | Default | Meaning |
|---|---:|---|
| `motion_timeout_s` | `300.0` | Wall-clock wait per MoveIt response, in seconds |
| `speed_scale` | `0.50` | Joint-space transit speed and acceleration scale |
| `approach_speed_scale` | `0.20` | Cartesian approach to the HDD |
| `extraction_speed_scale` | `0.15` | Extraction, lowering and retreat |
| `placement_xyz_base` | `[0.18, 0.22, 0.13]` | TCP release position in `base_link`, in metres |
| `placement_approach_m` | `0.08` | Height above the release position before descent |

Append `-p motion_timeout_s:=600.0` to the command for a ten-minute response timeout. This changes the node’s wait deadline; collision and IK failures still report immediately.

## 1. Project Overview

Future Data Center is a robotics research and development project exploring the use of Physical AI to automate hardware maintenance inside data centers. The objective is to develop a robotic system capable of perceiving server components, understanding their spatial configuration, and autonomously performing removal and insertion tasks.

The prototype uses a FANUC CRX-3iA collaborative arm fixed to the deck of a differential-drive autonomous mobile robot (AMR). A generic parallel gripper is mounted on the arm's flange. The maintenance scene combines the mobile manipulator with the custom Dell PowerEdge R260 server model.

The planned pipeline connects RF-DETR detections to RGB-D pose estimation, TF2 transformation, MoveIt planning and a feedback-driven task state machine.

## 2. Project Objectives

- Develop an articulated server simulation with movable components and functional release mechanisms.
- Integrate a FANUC CRX robot, gripper and RGB/RGB-D perception system.
- Detect and localize server components in real time.
- Implement autonomous component removal and insertion using vision-guided control.
- Validate the HDD/button and status-light detectors across rack slots and camera poses.
- Evaluate RGB-D detection and manipulation in Gazebo, then transfer the detector to real camera data when available.
- Measure task success, execution time, detection confidence, pose error and recovery behavior.
- Establish a modular architecture suitable for future sim-to-real deployment.

## 3. Target Maintenance Tasks

| Task | Intended operation | Priority |
|---|---|---|
| HDD removal | Locate drive, press release button, grasp carrier and extract along its guide | Primary |
| HDD insertion | Align carrier with bay, insert and verify seating | Primary |
| Cable removal | Identify connector, grasp and extract; release latch where applicable | Secondary |
| Cable insertion | Align connector, insert and verify seating | Secondary |
| RAM removal | Release retention clips, grasp and extract module | Future |
| RAM insertion | Align keyed module, seat and verify retention clips | Future |

Initial simulations will simplify connector geometry, latch behavior and contact mechanics while preserving the essential manipulation sequence. Actual server servicing requirements, including power isolation and ESD protection, must be addressed before physical deployment.

## 4. System Architecture

### Method A — Vision-Guided Control

```mermaid
flowchart TD
    A[RGB or RGB-D Camera] --> B[Component Detection]
    B --> C[3D Pose Estimation]
    C --> D[TF2 Coordinate Transformation]
    D --> E[Task State Machine]
    E --> F[MoveIt 2 Motion Planning]
    F --> G[Robot Controller]
    G --> H[Robot and Gripper]
    H --> I[Contact and Task Feedback]
    I --> E
```

The perception system identifies the target and estimates its pose relative to the robot. A task state machine defines the manipulation sequence, while MoveIt 2 plans collision-aware approach and retreat motions. Cartesian or compliant control handles contact-sensitive operations where appropriate. Feedback verifies progress and triggers recovery when necessary.

RF-DETR identifies components in the image. Depth and TF2 are needed to locate them in 3D before the task manager can request motion.

### Button Force Feedback

The Gazebo proof of concept includes a simulated button-force sensor. The bay plugin publishes:

```text
/bay/press_force  geometry_msgs/msg/WrenchStamped
```

The current implementation reports the measured release-button joint effort as the normal force estimate. During `PRESS_BUTTON`, the task manager requires fresh force feedback and stops if `max_press_force` is exceeded. The demo limit is 5.0 N and can be changed in `src/datacenter_task_manager/config/demo.yaml`. This is a simulation safety gate, not a calibrated physical force sensor; a real robot version should replace it with wrist force/torque or gripper force feedback while keeping the same task-manager safety interface.

### HDD button identification in Gazebo

The center rack uses the supplied OpenCV `DICT_4X4_1000` patterns in order. The 9.6 mm labels include a white margin. For pose estimation, use the 7.68 mm black square as the marker size. Each HDD carries its own PNG texture at the same height as the blue button. The gap from the button’s right edge to the label’s left edge is 10 mm (20.3 mm center to center).

| Server unit | Button 1 through 6 |
| --- | --- |
| Original | 23, 22, 21, 20, 19, 18 |
| Slot 01 | 17, 16, 15, 14, 13, 12 |
| Slot 02 | 11, 10, 9, 8, 7, 6 |
| Slot 03 | 5, 4, 3, 2, 1, 0 |

Racks 1, 2, 4, and 5 use ascending IDs in blocks of 24 starting at 24, 48, 72, and 96. Move the wrist close enough to resolve the cells. The vision node's `target_slot` parameter selects the center rack button. For example, `slot_01_bay_1` selects ID 17. The node publishes the observed ID on `/targets/bay_marker_id`. The marker pose follows the HDD during ejection and stays fixed relative to the HDD when the button depresses.

### Wrist RGB-D camera

The AMR + CRX uses one RGB-D camera mounted to `tool0`. The camera publishes `/bay/image_raw`, `/bay/depth/image_raw`, and `/bay/camera_info`. Its optical frame is `wrist_camera_optical`. The mounting pose is defined in `src/datacenter_amr_description/urdf/amr_crx.urdf.xacro`.

### RF-DETR Detection and Planned Depth Integration

Follow [RUN_COMMANDS.txt](RUN_COMMANDS.txt) to launch the scene, MoveIt and the viewer. Local inference requires a Python environment with `rfdetr` and the project's `weights.pt` checkpoint. Set `RFDETR_WEIGHTS` to its path. The checkpoint is stored separately from Git. No API key is required for local inference.

The detector reads `/bay/image_raw`. View `/bay/annotated` in the separate viewer or an RViz **Image** display. Blue boxes mark `HDD` and lime boxes mark `HDD_BTN`. With `vision_msgs` installed, the node also publishes timestamped 2D boxes on `/detections`.

```mermaid
flowchart TD
    A[RGB-D Camera] --> B[RF-DETR Medium]
    A --> C[Depth Image]
    B --> D[2D Boxes and Class Confidence]
    C --> E[Median Depth in Each Box]
    D --> F[3D Camera-Frame Targets]
    E --> F
    F --> G[TF2 to base_link]
    G --> H[Target Monitor and Confidence Gate]
    H --> I[HDD Task State Machine]
    I --> J[MoveIt 2 and Gripper Controller]
    J --> K[Bay State and Vision Feedback]
    K --> I
```

The HDD checkpoint has two classes. Status-light inspection uses a separate seven-class checkpoint; its camera positioning uses the chassis marker and camera calibration rather than a symbol bounding box.

## 5. Simulation Environments

| Feature | Gazebo | NVIDIA Isaac Sim |
|---|---|---|
| Role | Primary development and baseline testing | Secondary simulation and validation |
| Robot description | URDF/Xacro, converted to simulation-compatible SDF where needed | URDF import and USD articulation |
| ROS 2 interface | Gazebo Classic with `gazebo_ros2_control` in the current prototype | ROS 2 bridge and articulation control (planned) |
| Perception | Simulated RGB/RGB-D sensors | RTX-based simulated cameras |
| RF-DETR training | Roboflow with labeled RGB images | Optional domain-randomized images and validation |
| Domain randomization | Custom scene and sensor variations | USD scene and Replicator-based variations |

Both simulators will expose a common observation and action interface where practical. Simulator-specific adapters will handle sensors, joint commands, reset behavior and physics configuration. A policy trained in one simulator is not assumed to transfer directly to the other without validation or adaptation.

## 6. Technology Stack

| Layer | Proposed technology |
|---|---|
| Robot | FANUC CRX-3iA on a generic differential-drive AMR |
| Gripper | Simulated parallel gripper with a 10 mm closed gap and 80 mm maximum opening |
| Server | Custom Dell PowerEdge R260 CAD model |
| CAD | Autodesk Fusion 360 |
| Robot and asset formats | URDF, Xacro, STL, SDF, USD |
| Middleware | ROS 2 Humble, TF2 |
| Simulation | Gazebo, NVIDIA Isaac Sim |
| Motion planning | MoveIt 2 |
| Robot control | ros2_control or simulator-specific articulation adapter |
| Perception | RF-DETR Medium (HDD/button), RF-DETR Small (panel symbols), OpenCV and TF2 |
| Detector runtime | Local Python `rfdetr` inference on CUDA or CPU |
| Data collection | rosbag2, extracted RGB frames and YOLO labels |
| Programming | Python, C++ where required |

The arm description reuses FANUC's official meshes and kinematics. Mock arm control uses the [`fanuc_driver` Humble branch](https://github.com/FANUC-CORPORATION/fanuc_driver/tree/humble).

## 7. Server Digital Model

The server is modeled in Fusion 360 using separate components for independently movable parts. The exported description is in `src/Dell_description/`. Its RViz launch displays the server upright with the rack at floor level and isolates the display's ROS topics from other joint-state and TF publishers. Collision geometry and basic contact behavior are validated; latch behavior is not implemented yet.

The simulation asset should include:

- Fixed chassis and drive bays.
- Prismatic joints for HDD carriers with realistic travel limits.
- Release-button joints and a simplified latch/pop-out mechanism.
- Separate visual and collision geometry where appropriate.
- Valid mass, inertia, friction and joint parameters.
- Optional status indicators and camera-visible symbols.
- Stable reference frames for component localization.

The model is a functional simulation approximation, not a manufacturer-certified digital twin.

## 8. Detection Dataset and Training Pipeline

The first dataset is a detection dataset, not an action-policy dataset. Each labeled RGB frame should contain the visible server components needed by the task manager.

| Field | Description |
|---|---|
| Image | RGB frame from the bay camera |
| Labels | Bounding boxes and class names for `hdd`, `hdd_btn` and status lights |
| Depth association | Matching depth frame or a recorded depth timestamp |
| Scene metadata | Rack index, HDD slot, camera pose and lighting condition |
| Split metadata | Train, validation and test scene/pose split |

Training and integration workflow:

1. Capture RGB-D frames with varied rack slots, camera poses, lighting and ejection positions.
2. Label `HDD` and `HDD_BTN` and review small or occluded examples.
3. Split by scene and pose, not only by adjacent frames from the same run.
4. Train RF-DETR Medium and save the model, class map and preprocessing settings.
5. Validate precision, recall, confidence calibration and missed-target behavior.
6. Wrap inference in a ROS 2 node that publishes detections with image timestamps.
7. Fuse each valid box with median depth and transform the target into `base_link`.
8. Gate motion on confidence, depth validity, TF availability and target freshness.
9. Evaluate the complete button, ejection, grasp and extraction sequence.

A pilot dataset of several hundred varied frames is a starting experiment, not a guarantee of sufficient detector coverage. Add hard negatives and failure frames whenever the detector produces a false target.

## 9. Repository Structure and Quick Start

```text
Datacenter_ws/
├── README.md
└── src/
    ├── Dell_description/             # Populated rack URDF, RViz viewer and Gazebo row
    ├── server_R260_1U_description/   # Reusable 1U chassis, drives and release buttons
    ├── datacenter_amr_description/   # AMR, CRX, gripper and controllers
    └── datacenter_moveit_config/     # CRX-3iA MoveIt arm planning configuration
```

Follow the [AMR package build instructions](src/datacenter_amr_description/README.md#build-from-source-on-another-humble-machine) to install the FANUC dependencies and build the overlay. Then run from the workspace root:

```bash
source /opt/ros/humble/setup.bash
source .amr_install/setup.bash
ros2 launch datacenter_amr_description amr.launch.py
```

The default launch opens RViz with joint sliders. Add `mode:=gazebo` for the Gazebo Classic simulation or `mode:=mock` for FANUC mock arm control.

### Shared AMR and server maintenance scene

Start the shared Gazebo scene with one centered Dell rack and the CRX-3iA AMR. The AMR defaults to `y=-0.55` m; override it with `amr_y:=...` when needed.

```bash
source /opt/ros/humble/setup.bash
source .amr_install/setup.bash
source install/setup.bash
ros2 launch datacenter_amr_description maintenance_scene.launch.py gui:=true rviz:=false
```

Run MoveIt against that same scene in separate terminals:

```bash
ros2 launch datacenter_moveit_config move_group.launch.py
ros2 launch datacenter_moveit_config moveit_rviz.launch.py
```

MoveIt currently plans and executes the six CRX-3iA arm joints through `/arm_controller/follow_joint_trajectory`. The gripper remains controlled separately through `/gripper_controller/commands`. Do not start `demo.launch.py`, `rsp.launch.py`, or `spawn_controllers.launch.py` with the shared Gazebo scene.

### Five-rack Gazebo scene

Run from the workspace root on ROS 2 Humble with Gazebo Classic, `gazebo_ros`, and `gazebo_dev` installed:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select datacenter_rack_gazebo Dell_description server_R260_1U_description
source install/setup.bash
ros2 launch Dell_description server_row.launch.py
```

Each of the five rack positions uses the same [populated_rack.urdf](src/Dell_description/urdf/populated_rack.urdf). The original Dell rack and its server are retained. Three additional R260 1U chassis are mounted **inside** each rack, aligned to its original front panel. Their centers are at 528.6, 578.6 and 628.6 mm above the floor (50 mm pitch); the rack top is at 2,000 mm. Only the rack base is anchored. Each assembly has 24 drive slides and 24 release-button joints, with the exported axes and travel limits. Add `gui:=false` for headless simulation.

To inspect a single populated rack in RViz after building and sourcing the workspace:

```bash
ros2 launch Dell_description populated_rack_rviz.launch.py
```

In RViz, `slot_01_Slider_42` previews HDD 1 travel (0–0.2 m) and `slot_01_Slider_2` previews its release button. In Gazebo, these exported joints operate independently; latch behavior is not yet implemented.

To regenerate the URDF after changing the CAD descriptions, run `ros2 run Dell_description export_populated_rack src/Dell_description/urdf/populated_rack.urdf` against the updated installed packages, then rebuild `Dell_description`.

For a close-up of the four servers in the center rack, run the following command in place of the default launch.

```bash
ros2 launch Dell_description server_row.launch.py closeup:=true
```

![Blender preview of four textured R260 units with illuminated indicators](docs/populated-rack.jpg)

The blue status strip, green data and PCIe icons, green power indicators and six green drive-health icons use steady emissive materials. They remain lit independently of simulated activity. The image above is a Blender preview. Gazebo Classic lighting can differ.

The chassis and drive trays use UV-mapped COLLADA visuals with a shared [texture atlas](src/Dell_description/meshes/r260.png). Keep the PNG alongside the DAE files. The original STL meshes still define collisions.

## 10. Development Roadmap

### Phase 1 — Shared Simulation Foundation

- [x] Select Dell PowerEdge R260 as the reference server.
- [x] Create initial server CAD model in Fusion 360.
- [x] Define HDD carrier and release-button joints in CAD.
- [x] Export the Dell server description and bring it up in RViz with the chassis upright at floor level.
- [x] Create the differential-drive AMR description and mount the official CRX-3iA to its deck in a single URDF tree.
- [x] Add a flange-mounted parallel gripper with a centered `grasp_tcp`; measure the 10 mm closed and 80 mm open fingertip gaps from collision geometry.
- [x] Validate the mobile manipulator URDF tree and FANUC mesh references, and bring it up in RViz.
- [x] Execute a test arm trajectory with FANUC's Humble mock controller.
- [x] Bring up base, arm and gripper controllers in Gazebo Classic; verify forward and turning wheel odometry and both jaw endpoints.
- [x] Assemble the original server and three additional 1U units inside one articulated rack URDF; expose all 48 sliders in RViz.
- [x] Instantiate five populated racks in Gazebo and verify motion of a sample HDD and release button.
- [x] Validate collision geometry and exercise button/carrier travel and reset in Gazebo; measure contact and no-command drift.
- Gazebo check: the button reached −5 mm and returned to zero; HDD 1 reached 10, 50 and 200 mm and returned to zero. Three cycles completed with under 0.5 mm maximum drift in untouched joints. A probe contacted the HDD collision mesh; rack-to-ground contact remained negligible.
- [ ] Model and test a press-to-release HDD latch.

### Phase 2 — Vision-Guided Control in Gazebo

- [x] Build a shared Gazebo maintenance scene with the AMR and Dell server.
- [x] Add an RGB-D camera and configure the `wrist_camera_link` and `wrist_camera_optical` TF frames.
- [x] Configure MoveIt 2 arm planning for the CRX-3iA.
- [x] Add the simplified bay guard and HDD collision object handling to the MoveIt planning scene.
- [x] Implement color/depth component detection and pose estimation for the button and HDD.
- [x] Transform target poses into the `base_link` robot frame with TF2.
- [~] Button press/release, carrier ejection, grasp, extraction and deck placement have been demonstrated in Gazebo. HDD insertion remains future work.
- [~] Add feedback, failure detection and recovery. Bay state, simulated press force, cancellation and force-limit recovery are implemented; full recovery validation is still pending.
- [ ] Measure baseline performance.

### Phase 2 Current Status

The earlier color-based demonstration reached `PRESSED`, `RELEASE_BUTTON`, `EJECTED` and `DETECT_HDD`. Those results predate removal of the colored stickers.

The current detector provides 2D boxes. The task needs fresh `geometry_msgs/msg/PoseStamped` targets in `base_link`, including after ejection. Validate the complete manipulation sequence in this order:

```text
LATCHED -> PRESSED -> EJECTING -> EJECTED -> GRASPED -> PLACED
```

The next validation sequence is:

1. Fuse `HDD` and `HDD_BTN` detections with depth and publish `/targets/hdd` and `/targets/button`.
2. Confirm `/bay/joints` shows button displacement and `/bay/state` reaches `EJECTED` after approximately 100 mm carrier travel.
3. Confirm the ejected HDD has a fresh pose in `base_link`.
4. Confirm status-light detections are published for verification only.
5. Confirm the simplified grasp assist detaches the HDD only when both fingers are in the grasp region.
6. Confirm extraction, placement, release and `PLACED` state.
7. Confirm an excessive button force stops the task without ejection.
8. Record timing, confidence, pose error, force, failure reason and reset behavior for at least three complete cycles.

### Your Coding Tasks

<!-- TASK 6: After running the parameter experiments, add a short table here
     recording each parameter combination, whether PRESSED was reached, whether
     EJECTED was reached, and the observed failure reason. Use measured results. -->

These tasks are intentionally small. Work through them in order, run the listed command, and commit each completed task separately if possible.

#### Task 1 — Run and inspect the target monitor

The starter node is `datacenter_task_manager/target_monitor.py`. It subscribes to `/targets/button` and `/targets/hdd`, prints each pose, and warns when a target has not updated for one second.

Build and run it:

```bash
colcon build --packages-select datacenter_task_manager --symlink-install
source install/setup.bash
ros2 run datacenter_task_manager target_monitor
```

While the demo is running, inspect the inputs:

```bash
ros2 topic echo /targets/button
ros2 topic echo /targets/hdd
ros2 topic echo /hdd_task/state
```

Understand the subscription callback, `PoseStamped` fields, timer callback, and why this node uses wall-clock time for staleness.

#### Task 2 — Add a configurable stale timeout

Add a ROS parameter named `stale_after_s`, defaulting to `1.0`, and use it instead of the hard-coded `1.0` in `check_targets()`.

Verify it with:

```bash
ros2 run datacenter_task_manager target_monitor --ros-args -p stale_after_s:=3.0
```

#### Task 3 — Add a target status topic

Publish a `std_msgs/msg/String` message on `/targets/status` from `check_targets()`. The message should identify whether `button`, `hdd`, or both are stale. Keep the output simple, for example `button=ok hdd=stale`.

#### Task 4 — Add a small unit test

Create `test/test_target_monitor.py`. Test the callback without launching Gazebo: construct a `PoseStamped`, call `target_received('button', message)`, and assert that the button timestamp is no longer `None`.

#### Task 5 — Investigate the button press

Inspect `datacenter_server_control/src/bay.cpp` and `datacenter_task_manager/datacenter_task_manager/task.py`. Use these commands during a demo:

```bash
ros2 topic echo /bay/state
ros2 topic echo /bay/joints
ros2 topic echo /hdd_task/state
```

Change only one parameter at a time in `config/demo.yaml`, such as `press_m` or `approach_m`, and record which change affects the result. Do not increase force or add complex physics yet.

#### Task 6 — Document one experiment

Add a short table to the README with the parameter values tested, whether `PRESSED` was reached, whether `EJECTED` was reached, and the failure reason. This is the first baseline-performance record for Phase 2.

For help with any task, first include the command output and the small code section you changed. The goal is to understand each ROS 2 concept rather than complete every task quickly.

#### Task 7 — Map the trained classes (completed)

`CLASS_NAMES` in [the detector](src/datacenter_vision_control/datacenter_vision_control/yolo_detector.py) maps ID 1 to `HDD` and ID 2 to `HDD_BTN`.

#### Task 8 — Capture and review training frames

Record RGB frames while changing the rack slot, AMR position, camera view and lighting. Keep frames where the HDD is partly occluded or the status light is dim. Do not label depth images as RGB training images.

For each frame, record the scene condition in a small CSV or README table. The first dataset should include positive examples and hard negatives where no target is present.

#### Task 9 — Train RF-DETR Medium (completed)

The two-class Roboflow checkpoint runs locally. Measure precision, recall and latency on held-out scenes before using detections for control.

#### Task 10 — Build the ROS 2 detector wrapper (completed)

`bay_yolo_detector` publishes the annotated image with the source frame timestamp. The detector runs independently of the motion controller.

### Phase 3 — RGB-D Control in Gazebo

- [x] Mount the wrist RGB-D camera on `tool0` and correct its orientation.
- [x] Remove ArUco boards and colored stickers while retaining the HDD bay plugin.
- [x] Use Gazebo simulation time by default in MoveIt, RViz and the detector launch.
- [x] Train RF-DETR Medium for `HDD` and `HDD_BTN` and run local inference.
- [x] Verify live bounding boxes, labels, confidence scores and detection count.

- [ ] Record RGB-D frames from varied rack slots, camera poses and lighting conditions.
- [x] Integrate the trained status-light detector and publish per-server health summaries.
- [ ] Validate status-light accuracy on held-out slots.
- [ ] Fuse detections with depth and publish timestamped target poses.
- [x] Report indicator health separately from the operator-requested camera inspection move.
- [ ] Replace the temporary color detector in the integrated launch.
- [ ] Validate the complete HDD task with confidence, TF and stale-target gates.

### Phase 4 — Robustness and Real-Camera Validation

- [ ] Evaluate RF-DETR under lighting, pose, occlusion and depth-noise variations.
- [ ] Add hard-negative frames for false HDD, button and status-light detections.
- [ ] Test the detector with recorded real RGB-D images when available.
- [ ] Compare Ultralytics and ONNX Runtime inference if runtime latency requires it.
- [ ] Add detector health reporting, confidence logging and automatic recovery.
- [ ] Measure end-to-end success rate and detection-to-action latency.

### Phase 5 — Future Expansion

- [ ] Extend to cable and RAM manipulation.
- [ ] Introduce force-aware manipulation and improved gripper design.
- [ ] Validate on physical hardware with supervised safety procedures.
- [ ] Add autonomous navigation and docking between server racks to the existing simulated AMR.
- [ ] Add task scheduling, fault diagnosis and maintenance verification.

## 11. Evaluation Metrics

| Metric | Measurement |
|---|---|
| Task success rate | Successful complete operations / attempted operations |
| Execution time | Time from task initiation to verified completion |
| Generalization | Success on unseen target poses and visual conditions |
| Contact safety | Unintended collisions and excessive simulated contact forces |
| Final placement | Position/orientation error and seating verification |
| Inference latency | Observation-to-action processing time |
| Recovery | Ability to detect and safely handle failed operations |

Use comparable test conditions for both methods. Report simulator-specific results separately and record failure modes, not only successful demonstrations.

## 12. Initial Timeline

| Week | Target |
|---|---|
| 1 | Shared simulation foundation and RGB-D vision-guided HDD baseline in Gazebo |
| 2 | Detection dataset, RF-DETR training and RGB-D task integration |
| 3 | Robustness testing and real-camera validation |

The three-week schedule is an initial target, not a progress report. HDD manipulation takes priority over cable and RAM servicing and autonomous navigation.

## 13. Future Vision

The long-term objective is an autonomous mobile manipulation system capable of navigating data center aisles, identifying target servers, performing authorized hardware maintenance and verifying task completion. Simulation will serve as a development and testing platform for perception, motion planning, control and safety before any real-world deployment.

## 14. References

- [ROS 2 documentation](https://docs.ros.org/)
- [MoveIt 2 documentation](https://moveit.picknik.ai/)
- [Gazebo documentation](https://gazebosim.org/docs)
- [NVIDIA Isaac Sim documentation](https://docs.isaacsim.omniverse.nvidia.com/)
- [LeRobot](https://github.com/huggingface/lerobot)

## 15. Project Status and Limitations

Gazebo demonstrations include vision-guided HDD ejection, extraction and deck placement, and per-chassis red/green indicator reporting. The 250 mm inspection command checks the achieved optical pose after movement; repeatability across racks has not been established. HDD insertion, real-hardware operation and autonomous rack-to-rack servicing remain unverified. Indicator colors describe the simulated panel, not an independent diagnosis of server hardware.

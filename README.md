# Future Data Center — Vision-Guided Maintenance Robot

> Autonomous server maintenance using YOLO detection, RGB-D localization and scripted robotic manipulation.

**Project status:** CRX-3iA mobile manipulator, shared AMR/server Gazebo scene, RGB-D perception, MoveIt arm planning, simulated HDD ejection, button-force feedback and ArUco bay references are available; reliable HDD extraction integration is next | **Framework:** ROS 2 Humble

### Current Implementation Status

Completed so far:

- Shared AMR/server Gazebo maintenance scene with MoveIt control.
- Stationary-base TF setup for the maintenance scene.
- Simplified HDD bay ejection and post-ejection fallback behavior.
- HDD service state machine with button pressing and ejection states.
- Simulated button force feedback on `/bay/press_force` using `geometry_msgs/msg/WrenchStamped`.
- Button force-limit safety gate with a configurable 5.0 N demo limit.
- Fixed ArUco bay references for `slot_01` bay 1 (ID 23) and bay 2 (ID 24).
- Selected-bay ArUco detection and TF-transformed marker output.
- Empty `datacenter_vision_control` ROS 2 package with YOLO-ready `train` and `test` image/label folders.

Validated so far:

- `datacenter_amr_description`, `datacenter_task_manager` and `datacenter_vision_control` build successfully with `colcon`.
- The earlier demo validation reached button press, release and ejection states.

Still pending runtime validation:

- ArUco visibility and pose accuracy in Gazebo.
- Force-limit abort behavior during a live press.
- Fresh post-ejection HDD detection, grasp, extraction and placement.
- YOLO model training and integration.

### Current Demo Test

Build the workspace and launch the HDD demo without the Gazebo GUI first:

```bash
source /opt/ros/humble/setup.bash
source .amr_install/setup.bash
colcon build
source install/setup.bash
ros2 launch datacenter_task_manager hdd_demo.launch.py gui:=false enable_rgbd:=true
```

The launch should start `gzserver`, MoveIt, `vision` and `service_hdd`. The task initially reports `DETECT_BUTTON` while it waits for `/targets/button` and `/targets/hdd` messages. Monitor the task and bay states from another terminal:

```bash
source /opt/ros/humble/setup.bash
source .amr_install/setup.bash
source install/setup.bash
ros2 topic echo /hdd_task/state
ros2 topic echo /bay/state
```

The expected button/ejection sequence is `APPROACH_BUTTON`, `PRESS_BUTTON`, `RELEASE_BUTTON`, `WAIT_FOR_EJECTION`, followed by the bay state `LATCHED`, `PRESSED`, `EJECTED`. The temporary color-fiducial detector still supplies the HDD and button poses; ArUco identifies the selected bay but does not replace those target detections yet.

If a previous launch is still running, stop it with `Ctrl+C` before starting another one. Otherwise Gazebo may report that `datacenter_amr` already exists or that controllers are already loaded. The MoveIt Octomap message about missing 3D sensor plugins is expected for this demo. OpenCV ArUco detection supports both the older ROS OpenCV API and the newer `DetectorParameters` API.

## 1. Project Overview

Future Data Center is a robotics research and development project exploring the use of Physical AI to automate hardware maintenance inside data centers. The objective is to develop a robotic system capable of perceiving server components, understanding their spatial configuration, and autonomously performing removal and insertion tasks.

The prototype uses a FANUC CRX-3iA collaborative arm fixed to the deck of a differential-drive autonomous mobile robot (AMR). A generic parallel gripper is mounted on the arm's flange. The custom Dell PowerEdge R260 server model is available as a separate description package; integrating it with the mobile manipulator for HDD servicing is the next simulation milestone.

The project uses one primary manipulation architecture: YOLO-based visual detection followed by RGB-D pose estimation, TF2 transformation, MoveIt planning and a feedback-driven task state machine. This keeps the system inspectable and makes it possible to measure exactly which stage failed.

## 2. Project Objectives

- Develop an articulated server simulation with movable components and functional release mechanisms.
- Integrate a FANUC CRX robot, gripper and RGB/RGB-D perception system.
- Detect and localize server components in real time.
- Implement autonomous component removal and insertion using vision-guided control.
- Train and validate a YOLO detector for HDDs, release buttons and server status lights.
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

The detector and controller are deliberately separate. YOLO only answers “what and where in the image?”; depth and TF2 estimate the 3D target pose; the task manager decides “what action is safe next?”

### Button Force Feedback

The Gazebo proof of concept includes a simulated button-force sensor. The bay plugin publishes:

```text
/bay/press_force  geometry_msgs/msg/WrenchStamped
```

The current implementation reports the measured release-button joint effort as the normal force estimate. During `PRESS_BUTTON`, the task manager requires fresh force feedback and stops if `max_press_force` is exceeded. The demo limit is 5.0 N and can be changed in `src/datacenter_task_manager/config/demo.yaml`. This is a simulation safety gate, not a calibrated physical force sensor; a real robot version should replace it with wrist force/torque or gripper force feedback while keeping the same task-manager safety interface.

### Adding a custom RGB-D camera

The built-in camera is off by default in the maintenance scene and HDD demo. Add your own camera and fixed mount in `src/datacenter_amr_description/urdf/amr_crx.urdf.xacro`. Give it a visual housing if you want to see it in Gazebo. The vision node needs aligned RGB and depth plus camera calibration and a TF path from the optical frame to `base_link`. Use `/bay/image_raw`, `/bay/depth/image_raw`, and `/bay/camera_info` for the existing vision node. Use `enable_rgbd:=true` to run the original camera.

### ArUco Bay References

The maintenance scene includes two fixed `DICT_4X4_1000` ArUco references on `slot_01`:

| Bay | Marker ID | Target slot value |
|---|---:|---|
| 1 | 23 | `slot_01_bay_1` |
| 2 | 24 | `slot_01_bay_2` |

The RGB-D vision node detects the selected marker and publishes its TF-transformed pose on `/targets/bay_marker`, with the ID on `/targets/bay_marker_id`. Select the bay when launching the integrated demo:

```bash
ros2 launch datacenter_task_manager hdd_demo.launch.py enable_rgbd:=true target_slot:=slot_01_bay_2
```

The marker is a fixed bay reference, not an HDD pose. YOLO/RGB-D detection remains responsible for locating the movable HDD and release button relative to that reference.

### YOLO Detection Architecture

```mermaid
flowchart TD
    A[RGB-D Camera] --> B[YOLO Detector]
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

The first detector classes are `hdd`, `hdd_btn`, `status_power`, `status_health` and `status_fault`. Status-light classes may be expanded after the first dataset review. A detection is usable only when its confidence, depth validity, frame transform and age checks pass.

## 5. Simulation Environments

| Feature | Gazebo | NVIDIA Isaac Sim |
|---|---|---|
| Role | Primary development and baseline testing | Secondary simulation and validation |
| Robot description | URDF/Xacro, converted to simulation-compatible SDF where needed | URDF import and USD articulation |
| ROS 2 interface | Gazebo Classic with `gazebo_ros2_control` in the current prototype | ROS 2 bridge and articulation control (planned) |
| Perception | Simulated RGB/RGB-D sensors | RTX-based simulated cameras |
| YOLO training | External Python workflow using labeled RGB images | Optional domain-randomized images and validation |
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
| Perception | YOLO detector, RGB-D processing, OpenCV and TF2 |
| Detector runtime | Ultralytics or ONNX Runtime wrapper, to be selected during Task 2 |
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

## 8. YOLO Dataset and Training Pipeline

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
2. Label the five initial detector classes and review small/occluded examples.
3. Split by scene and pose, not only by adjacent frames from the same run.
4. Train a small YOLO model and save the model, class map and preprocessing settings.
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

Each of the five rack positions uses the same [populated_rack.urdf](src/Dell_description/urdf/populated_rack.urdf). The original Dell rack and its server are retained. Three additional R260 1U chassis are mounted **inside** each rack, aligned to its original front panel. Their centers are at 528.6, 578.6 and 628.6 mm above the floor (50 mm pitch); the rack top is at 900 mm. Only the rack base is anchored. Each assembly has 24 drive slides and 24 release-button joints, with the exported axes and travel limits. Add `gui:=false` for headless simulation.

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

The blue status strip, cyan data icon, green power indicators and six green drive-health icons use steady emissive materials. They remain lit independently of simulated activity. The image above is a Blender preview. Gazebo Classic lighting can differ.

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
- [x] Add an RGB-D camera and configure the `bay_camera` and `bay_optical` TF frames.
- [x] Configure MoveIt 2 arm planning for the CRX-3iA.
- [x] Add the simplified bay guard and HDD collision object handling to the MoveIt planning scene.
- [x] Implement color/depth component detection and pose estimation for the button and HDD.
- [x] Transform target poses into the `base_link` robot frame with TF2.
- [~] Implement approach, button press, grasp, extraction and insertion sequences. Button press/release and carrier ejection have now been observed; grasp and extraction are not yet validated.
- [~] Add feedback, failure detection and recovery. Bay state, simulated press force, cancellation and force-limit recovery are implemented; full recovery validation is still pending.
- [ ] Measure baseline performance.

### Phase 2 Current Status

The integrated demonstration starts Gazebo, the CRX-3iA controllers, MoveIt 2, the RGB-D camera, the temporary color/depth vision node and the HDD task manager. Vision publishes `/targets/button` and `/targets/hdd` as `geometry_msgs/msg/PoseStamped` messages in `base_link`. A recent run reached `PRESSED`, `RELEASE_BUTTON`, `EJECTED` and `DETECT_HDD`.

The current blocker is post-ejection HDD localization: the RGB-D camera continues publishing, but the temporary detector does not produce a fresh HDD target after the carrier moves. The next implementation is the YOLO detector described in `docs/yolo_vision_architecture.md`. Do not mark the complete manipulation sequence as passed until the following states are observed in order:

```text
LATCHED -> PRESSED -> EJECTING -> EJECTED -> GRASPED -> PLACED
```

The next validation sequence is:

1. Replace the temporary color detector with YOLO `hdd` and `hdd_btn` detections.
2. Confirm `/bay/joints` shows button displacement and `/bay/state` reaches `EJECTED` after approximately 100 mm carrier travel.
3. Confirm YOLO plus depth produces a fresh ejected-HDD pose in `base_link`.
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

#### Task 7 — Create the YOLO class map

Create `perception/classes.txt` with one class per line, in this order:

```text
hdd
hdd_btn
status_power
status_health
status_fault
```

The class names are part of the model interface. Do not rename them casually after labeling images.

#### Task 8 — Capture and review training frames

Record RGB frames while changing the rack slot, AMR position, camera view and lighting. Keep frames where the HDD is partly occluded or the status light is dim. Do not label depth images as RGB training images.

For each frame, record the scene condition in a small CSV or README table. The first dataset should include positive examples and hard negatives where no target is present.

#### Task 9 — Label and train a small detector

Use a YOLO labeling tool to draw boxes around the five classes. Split by scene or pose, not by neighboring frames from one run. Train a small model first and record precision, recall, confidence threshold and inference time.

The model is not ready for robot control until it detects `hdd` and `hdd_btn` on a held-out rack slot.

#### Task 10 — Build the ROS 2 detector wrapper

Create `datacenter_task_manager/datacenter_task_manager/yolo_detector.py`. Subscribe to `/bay/image_raw`, run the model, and publish detections with class name, confidence and bounding box. Start with logging only; do not command the robot from this node.

After the 2D detector works, add depth fusion and reuse the existing target pose topics. Keep YOLO, pose estimation and task execution as separate steps so each one can be tested independently.

### Phase 3 — YOLO RGB-D Control in Gazebo

- [ ] Record RGB-D frames from varied rack slots, camera poses and lighting conditions.
- [ ] Label `hdd`, `hdd_btn`, `status_power`, `status_health` and `status_fault`.
- [ ] Train a small YOLO detector and validate it on held-out slots.
- [ ] Implement a ROS 2 YOLO detection node with confidence parameters.
- [ ] Fuse detections with depth and publish timestamped target poses.
- [ ] Add status-light verification without allowing lights to trigger arm motion.
- [ ] Replace the temporary color detector in the integrated launch.
- [ ] Validate the complete HDD task with confidence, TF and stale-target gates.

### Phase 4 — Robustness and Real-Camera Validation

- [ ] Evaluate YOLO under lighting, pose, occlusion and depth-noise variations.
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
| 2 | YOLO dataset, detector training and RGB-D task integration |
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

The Dell server and mobile manipulator can be displayed separately in RViz. The mobile manipulator has passed basic simulation smoke tests; button press/release and carrier ejection have been observed, while YOLO-based localization, HDD grasping, extraction and insertion remain unverified. No physical deployment results are available yet.

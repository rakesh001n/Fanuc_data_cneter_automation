# Future Data Center — Physical AI Robot

> Autonomous server maintenance using vision-guided robotic manipulation and imitation learning.

**Project status:** CRX-3iA mobile manipulator, shared AMR/server Gazebo scene and MoveIt arm planning are available; HDD task integration next | **Framework:** ROS 2 Humble

## 1. Project Overview

Future Data Center is a robotics research and development project exploring the use of Physical AI to automate hardware maintenance inside data centers. The objective is to develop a robotic system capable of perceiving server components, understanding their spatial configuration, and autonomously performing removal and insertion tasks.

The prototype uses a FANUC CRX-3iA collaborative arm fixed to the deck of a differential-drive autonomous mobile robot (AMR). A generic parallel gripper is mounted on the arm's flange. The custom Dell PowerEdge R260 server model is available as a separate description package; integrating it with the mobile manipulator for HDD servicing is the next simulation milestone.

Two manipulation approaches will be implemented and compared:

- **Vision-guided control:** Conventional perception, pose estimation, motion planning and feedback control.
- **ACT-based manipulation:** A learned visuomotor policy trained through imitation learning using Action Chunking Transformer (ACT).

The central research question is whether a learned visuomotor policy can perform server maintenance reliably under variations in component position, robot starting configuration and visual conditions, compared with a conventional vision-guided baseline.

## 2. Project Objectives

- Develop an articulated server simulation with movable components and functional release mechanisms.
- Integrate a FANUC CRX robot, gripper and RGB/RGB-D perception system.
- Detect and localize server components in real time.
- Implement autonomous component removal and insertion using vision-guided control.
- Collect synchronized robot demonstrations and train an ACT policy.
- Evaluate ACT inference in Gazebo and NVIDIA Isaac Sim.
- Compare task success, execution time, robustness and generalization.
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

This approach provides an interpretable baseline and can also generate expert demonstrations for ACT training.

### Method B — ACT-Based Physical AI

```mermaid
flowchart TD
    A[Expert Demonstrations] --> B[Synchronized Dataset]
    B --> C[ACT Training]
    C --> D[Trained Policy]
    E[Live Camera Images] --> D
    F[Robot Joint and Gripper State] --> D
    D --> G[Predicted Action Chunk]
    G --> H[Action Limits and Safety Supervisor]
    H --> I[Robot Controller]
    I --> J[Robot and Environment]
    J --> E
    J --> F
```

ACT learns manipulation behavior from demonstrations rather than requiring every motion to be explicitly programmed. It uses camera observations and robot state to predict a sequence of future actions. During inference, observations are refreshed and new action chunks are generated according to the configured execution strategy.

The initial policy will focus on HDD extraction. Insertion can be trained as a separate policy. Standard ACT is not inherently language-conditioned; a task selector can choose the appropriate trained policy.

MoveIt 2 may still be used for initial positioning, collision-aware transit and recovery. ACT is responsible for the learned manipulation segment.

## 5. Simulation Environments

| Feature | Gazebo | NVIDIA Isaac Sim |
|---|---|---|
| Role | Primary development and baseline testing | Secondary simulation and validation |
| Robot description | URDF/Xacro, converted to simulation-compatible SDF where needed | URDF import and USD articulation |
| ROS 2 interface | Gazebo Classic with `gazebo_ros2_control` in the current prototype | ROS 2 bridge and articulation control (planned) |
| Perception | Simulated RGB/RGB-D sensors | RTX-based simulated cameras |
| Demonstrations | ROS 2 recording or custom synchronized logger | Simulation callbacks or ROS 2 recording |
| ACT training | External Python/PyTorch workflow | External Python/PyTorch workflow |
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
| Perception | OpenCV, RGB-D processing, optional YOLO-based detector |
| Imitation learning | ACT, PyTorch, optionally LeRobot |
| Data collection | rosbag2 and/or custom dataset recorder |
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

## 8. ACT Dataset and Training Pipeline

Each demonstration episode will record synchronized observations and expert actions at a consistent control frequency.

| Field | Description |
|---|---|
| Camera observations | Fixed-view and/or wrist-mounted RGB images |
| Robot state | Joint positions and gripper state; optional velocities |
| Expert action | Joint position targets and gripper commands, or another consistently defined action representation |
| Timestamp | Observation/action synchronization |
| Episode metadata | Task, initial conditions, success and termination status |
| Optional feedback | Contact or force measurements for evaluation or an explicitly extended policy |

Training workflow:

1. Establish a reliable expert manipulation sequence using scripted control or teleoperation.
2. Record successful demonstrations with varied initial conditions.
3. Validate synchronization, action conventions and camera preprocessing.
4. Convert recordings into the selected ACT implementation's dataset format.
5. Split data by episode into training and validation sets.
6. Train ACT and save model checkpoints and normalization statistics.
7. Deploy inference using the same observation and action conventions.
8. Evaluate on unseen initial conditions and collect additional demonstrations where necessary.

A pilot dataset of approximately 20–50 successful episodes is a starting experiment, not a guarantee of sufficient training data. Expand coverage based on measured performance.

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
- [~] Implement approach, button press, grasp, extraction and insertion sequences. The state machine reaches the button, but the Gazebo button press is not yet detected reliably.
- [~] Add feedback, failure detection and recovery. State and cancellation topics/services exist; full recovery validation is still pending.
- [ ] Measure baseline performance.

### Phase 2 Current Status

The integrated demonstration currently starts Gazebo, the CRX-3iA controllers, MoveIt 2, the RGB-D camera, vision, and the HDD task manager. Vision publishes `/targets/button` and `/targets/hdd` as `geometry_msgs/msg/PoseStamped` messages in `base_link`. MoveIt reaches the button approach and enters `PRESS_BUTTON`.

The current blocker is the button-to-latch transition: the arm motion completes, but `/bay/state` does not become `PRESSED` before the task timeout. Do not mark the complete manipulation sequence as passed until the following states are observed in order:

```text
LATCHED -> PRESSED -> EJECTING -> EJECTED -> GRASPED -> PLACED
```

The next validation sequence is:

1. Fix the button press contact or target offset.
2. Confirm `/bay/joints` shows the button displacement and `/bay/state` returns to `LATCHED` after reset.
3. Confirm one press produces approximately 100 mm of carrier travel and reaches `EJECTED`.
4. Confirm vision detects the ejected HDD at its new position.
5. Confirm the simplified grasp assist detaches the HDD only when both fingers are in the grasp region.
6. Confirm extraction, placement, release, and `PLACED` state.
7. Record timing, failure reason, and reset behavior for at least three complete cycles.

### Your Coding Tasks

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

### Phase 3 — ACT in Gazebo

- [ ] Implement synchronized image, robot-state and action recording.
- [ ] Collect expert HDD manipulation demonstrations.
- [ ] Convert and validate the training dataset.
- [ ] Train ACT and evaluate validation loss.
- [ ] Integrate real-time policy inference with robot control.
- [ ] Add command limits and failure handling.
- [ ] Test learned behavior under unseen conditions.

### Phase 4 — ACT in Isaac Sim

- [ ] Import robot and server assets into USD.
- [ ] Configure articulations, contact physics and cameras.
- [ ] Establish ROS 2 bridge or native simulation adapter.
- [ ] Match observation and action conventions with Gazebo.
- [ ] Validate expert demonstrations and collect Isaac Sim data if needed.
- [ ] Test the Gazebo-trained policy and adapt or retrain if required.
- [ ] Evaluate lighting, pose and physics variations.
- [ ] Compare performance with Gazebo and the vision-guided baseline.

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
| 1 | Shared simulation foundation and vision-guided HDD baseline in Gazebo |
| 2 | Demonstration collection, ACT training and Gazebo inference |
| 3 | Isaac Sim integration, ACT validation and comparative evaluation |

The three-week schedule is an initial target, not a progress report. HDD manipulation takes priority over cable and RAM servicing and autonomous navigation.

## 13. Future Vision

The long-term objective is an autonomous mobile manipulation system capable of navigating data center aisles, identifying target servers, performing authorized hardware maintenance and verifying task completion. Simulation will serve as a development and testing platform for perception, learned manipulation, control and safety before any real-world deployment.

## 14. References

- [ROS 2 documentation](https://docs.ros.org/)
- [MoveIt 2 documentation](https://moveit.picknik.ai/)
- [Gazebo documentation](https://gazebosim.org/docs)
- [NVIDIA Isaac Sim documentation](https://docs.isaacsim.omniverse.nvidia.com/)
- [ACT — Learning Fine-Grained Bimanual Manipulation with Low-Cost Hardware](https://arxiv.org/abs/2304.13705)
- [LeRobot](https://github.com/huggingface/lerobot)

## 15. Project Status and Limitations

The Dell server and mobile manipulator can be displayed separately in RViz. The mobile manipulator has passed basic simulation smoke tests; HDD grasping, extraction and insertion in the shared scene remain unverified. No autonomous maintenance, trained-policy or physical deployment results are available yet.

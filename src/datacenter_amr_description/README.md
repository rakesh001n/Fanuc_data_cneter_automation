# Data center mobile manipulator (ROS 2 Humble)

The official FANUC CRX-3iA is fixed to a mounting plate on a generic differential-drive AMR. The parallel gripper attaches to `tool0`; `grasp_tcp` is centered between the fingertips. The default chassis is 600 × 600 × 150 mm, with 50 mm ground clearance and 125 mm drive-wheel radius. The gripper has a **10 mm closed inside gap**, an **80 mm maximum opening**, and 50 mm fingers.

## Run in this workspace

```bash
source /opt/ros/humble/setup.bash
source ~/Datacenter_ws/.amr_install/setup.bash
ros2 launch datacenter_amr_description amr.launch.py
```

The default opens RViz and joint sliders. `mode:=mock` uses FANUC's Humble mock arm control. `mode:=gazebo` runs the base, arm and gripper controllers in Gazebo Classic. For headless simulation add `gazebo_gui:=false rviz:=false`. Run one mode at a time to avoid overlapping joint state and TF publishers.

In Gazebo, send velocity commands to `/base_controller/cmd_vel_unstamped` (`geometry_msgs/msg/Twist`) and arm trajectories to `/arm_controller/follow_joint_trajectory`. The gripper expects stroke **per jaw**, in meters. Its right finger mimics the left along the opposite axis:

```bash
ros2 topic pub --once /gripper_controller/commands std_msgs/msg/Float64MultiArray '{data: [0.035]}'  # 80 mm open
ros2 topic pub --once /gripper_controller/commands std_msgs/msg/Float64MultiArray '{data: [0.0]}'    # 10 mm closed
```

Export the URDF, which references the installed FANUC mesh package:

```bash
xacro "$(ros2 pkg prefix --share datacenter_amr_description)/urdf/amr_crx.urdf.xacro" -o amr_crx.urdf
check_urdf amr_crx.urdf
```

Xacro accepts `mount_x`, `mount_y`, `mount_yaw`, `chassis_length`, `chassis_width`, `chassis_height`, `wheel_radius`, `wheel_separation`, `max_opening` and `finger_length`. Use meters and radians. Update `config/controllers.yaml` when changing the Gazebo wheel radius or track. The mount, passive casters and gripper are simulation approximations; HDD grasping and extraction have not been validated.

## Build from source on another Humble machine

From the workspace root:

```bash
git clone --filter=blob:none --sparse https://github.com/FANUC-CORPORATION/fanuc_description.git .amr_deps/fanuc_description
git -C .amr_deps/fanuc_description checkout fb40c9803a826ba68c7c8e28ba904a25efa7fcd2
git -C .amr_deps/fanuc_description sparse-checkout set fanuc_crx_description
git clone --branch humble https://github.com/FANUC-CORPORATION/fanuc_driver.git .amr_deps/fanuc_driver
git -C .amr_deps/fanuc_driver checkout 4666ea3e4c0f80eea9411798522e1f1710078ba3
git -C .amr_deps/fanuc_driver submodule update --init --recursive

source /opt/ros/humble/setup.bash
paths=(src/datacenter_amr_description .amr_deps/fanuc_description/fanuc_crx_description \
       .amr_deps/fanuc_driver/fanuc_libs .amr_deps/fanuc_driver/fanuc_hardware_interface)
rosdep install --from-paths "${paths[@]}" --ignore-src --rosdistro humble -y
colcon --log-base .amr_log build --base-paths "${paths[@]}" \
  --build-base .amr_build --install-base .amr_install \
  --packages-up-to datacenter_amr_description --cmake-args -DBUILD_TESTING=OFF
```

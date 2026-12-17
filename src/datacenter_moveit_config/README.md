# Data Center CRX-3iA MoveIt Configuration

This package configures MoveIt 2 for arm planning on the mobile manipulator.

## Gazebo use

Start the shared Gazebo scene first, then start MoveIt's planning server and RViz:

```bash
source /opt/ros/humble/setup.bash
source .amr_install/setup.bash
source install/setup.bash
ros2 launch datacenter_amr_description maintenance_scene.launch.py
ros2 launch datacenter_moveit_config move_group.launch.py
ros2 launch datacenter_moveit_config moveit_rviz.launch.py
```

Do not start `demo.launch.py`, `rsp.launch.py`, `spawn_controllers.launch.py`, or
`static_virtual_joint_tfs.launch.py` with the Gazebo scene. Those launches create
the standalone MoveIt fake robot or duplicate state/controller publishers.

MoveIt currently controls the six arm joints through
`/arm_controller/follow_joint_trajectory`. The Gazebo gripper remains controlled
separately through `/gripper_controller/commands`; it is intentionally not listed
as a MoveIt execution controller until its interface is changed to a trajectory
controller.

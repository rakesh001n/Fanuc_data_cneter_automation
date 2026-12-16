from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import xacro


def launch_setup(context):
    mode = LaunchConfiguration('mode').perform(context)
    share = FindPackageShare('datacenter_amr_description')
    config = PathJoinSubstitution([share, 'config', 'controllers.yaml'])
    model = Path(get_package_share_directory('datacenter_amr_description')) / 'urdf' / 'amr_crx.urdf.xacro'
    urdf = xacro.process_file(str(model), mappings={'control_mode': mode}).toxml()
    if mode == 'gazebo':
        # Gazebo Classic does not resolve package:// through the ament index.
        mesh_share = Path(get_package_share_directory('fanuc_crx_description'))
        urdf = urdf.replace('package://fanuc_crx_description/', mesh_share.as_uri() + '/')
    description = {'robot_description': urdf}

    def spawn_controller(name):
        return Node(package='controller_manager', executable='spawner', output='screen',
                    arguments=[name, '--controller-manager-timeout', '60'])

    actions = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[description, {'use_sim_time': mode == 'gazebo'}]),
        Node(package='rviz2', executable='rviz2',
             condition=IfCondition(LaunchConfiguration('rviz')),
             parameters=[{'use_sim_time': mode == 'gazebo'}],
             arguments=['-d', PathJoinSubstitution([share, 'config', 'amr.rviz'])]),
    ]
    if mode == 'description':
        actions.append(Node(package='joint_state_publisher_gui',
                            executable='joint_state_publisher_gui'))
    elif mode == 'mock':
        actions.extend([
            # Supply the URDF joints not exposed by FANUC's arm-only mock system.
            Node(package='joint_state_publisher', executable='joint_state_publisher',
                 name='amr_mock_joint_state_merger',
                 parameters=[{'source_list': ['/fanuc_mock_joint_states']}]),
            Node(package='controller_manager', executable='ros2_control_node',
                 parameters=[description, config],
                 remappings=[('/joint_states', '/fanuc_mock_joint_states')], output='screen'),
            spawn_controller('joint_state_broadcaster'),
            spawn_controller('arm_controller'),
        ])
    else:
        actions.extend([
            IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('gazebo_ros'), 'launch', 'gazebo.launch.py',
            ])), launch_arguments={'gui': LaunchConfiguration('gazebo_gui')}.items()),
            Node(package='gazebo_ros', executable='spawn_entity.py', output='screen',
                 arguments=['-entity', 'datacenter_amr', '-topic', 'robot_description',
                            '-z', '0.01']),
            *(spawn_controller(name) for name in ('joint_state_broadcaster', 'base_controller',
                                                  'arm_controller', 'gripper_controller')),
        ])
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='description',
                              choices=['description', 'mock', 'gazebo']),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('gazebo_gui', default_value='true'),
        OpaqueFunction(function=launch_setup),
    ])

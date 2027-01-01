from pathlib import Path
import os
from tempfile import TemporaryDirectory
from xml.etree import ElementTree as ET

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from Dell_description.server_row import build_world, configure_press_demo


def launch_setup(context):
    dell_share = Path(get_package_share_directory('Dell_description'))
    amr_share = Path(get_package_share_directory('datacenter_amr_description'))
    gazebo_share = Path(get_package_share_directory('gazebo_ros'))

    files = TemporaryDirectory(prefix='datacenter_maintenance_')
    world_file = Path(files.name) / 'maintenance.world'
    rack_index = int(LaunchConfiguration('rack_index').perform(context))
    world = build_world(
        dell_share, closeup=False, rack_indices=[rack_index],
        fault_indicators=LaunchConfiguration('fault_indicators').perform(context) == 'true',
    )
    demo = LaunchConfiguration('hdd_demo').perform(context) == 'true'
    if LaunchConfiguration('rack_pose_service').perform(context) == 'true':
        plugin = ET.SubElement(world.find('world'), 'plugin', name='rack_pose_monitor',
                               filename='libgazebo_ros_state.so')
        ET.SubElement(ET.SubElement(plugin, 'ros'), 'namespace').text = '/maintenance_sim'
    if demo:
        rack = world.find(f"world/model[@name='dell_server_{rack_index}']")
        configure_press_demo(rack, int(LaunchConfiguration('bay_id').perform(context)),
                             selectable=LaunchConfiguration('selectable_bays').perform(context) == 'true')

    world.write(world_file, encoding='utf-8', xml_declaration=True)

    amr_model = amr_share / 'urdf' / 'amr_crx.urdf.xacro'
    urdf = xacro.process_file(
        str(amr_model), mappings={'control_mode': 'gazebo'}
    ).toxml()
    fanuc_share = Path(get_package_share_directory('fanuc_crx_description'))
    urdf = urdf.replace(
        'package://fanuc_crx_description/',
        fanuc_share.as_uri() + '/',
    )

    def cleanup(unused_context):
        files.cleanup()

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(gazebo_share / 'launch' / 'gazebo.launch.py')),
        launch_arguments={
            'world': str(world_file),
            'gui': LaunchConfiguration('gui'),
        }.items(),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': urdf, 'use_sim_time': True}],
    )

    spawn_amr = TimerAction(
        period=3.0,
        actions=[
            Node(
                package='gazebo_ros',
                executable='spawn_entity.py',
                output='screen',
                arguments=[
                    '-entity', 'datacenter_amr',
                    '-topic', 'robot_description',
                    '-x', LaunchConfiguration('amr_x'),
                    '-y', LaunchConfiguration('amr_y'),
                    '-z', '0.01',
                    '-Y', LaunchConfiguration('amr_yaw'),
                ],
            ),
        ],
    )

    # One spawner waits for each controller before loading the next, even
    # when Gazebo takes longer than expected to initialize.
    start_controllers = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=['joint_state_broadcaster', 'base_controller', 'arm_controller',
                   'gripper_controller', '--controller-manager-timeout', '60',
                   '--service-call-timeout', '30'],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        condition=IfCondition(LaunchConfiguration('rviz')),
        parameters=[{'use_sim_time': True}],
        arguments=['-d', PathJoinSubstitution([
            FindPackageShare('datacenter_amr_description'),
            'config',
            'amr.rviz',
        ])],
    )

    # RF-DETR is installed in the same virtual environment used by the
    # status-light detector.  Using the system interpreter here silently
    # starts and immediately kills the HDD detector when rfdetr is absent.
    detector_python = os.getenv(
        'RFDETR_PYTHON',
        str(Path.home() / '.venv-bay-rfdetr/bin/python'),
    )
    if not Path(detector_python).exists():
        detector_python = 'python3'
    detector = Node(
        package='datacenter_vision_control',
        executable='bay_yolo_detector',
        name='bay_yolo_detector',
        condition=IfCondition(LaunchConfiguration('hdd_detector')),
        output='screen',
        parameters=[{
            'bay_id': ParameterValue(LaunchConfiguration('bay_id'), value_type=int),
            'selectable_bays': ParameterValue(LaunchConfiguration('selectable_bays'), value_type=bool),
            'use_sim_time': True,
        }],
        prefix=detector_python if os.getenv('RFDETR_WEIGHTS') else '',
    )

    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        gazebo,
        robot_state_publisher,
        spawn_amr,
        start_controllers,
        rviz,
        detector,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rack_pose_service', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('hdd_detector', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('hdd_demo', default_value='false', choices=['true','false']),
        DeclareLaunchArgument('selectable_bays', default_value='false', choices=['true','false']),
        DeclareLaunchArgument('fault_indicators', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rack_index', default_value='3', choices=['1', '2', '3', '4', '5']),
        DeclareLaunchArgument('bay_id', default_value='6',
                              choices=[str(value) for value in range(24)]),
        DeclareLaunchArgument('amr_x', default_value='0.0'),
        DeclareLaunchArgument('amr_y', default_value='-0.85'),
        DeclareLaunchArgument('amr_yaw', default_value='1.57079632679'),
        OpaqueFunction(function=launch_setup),
    ])

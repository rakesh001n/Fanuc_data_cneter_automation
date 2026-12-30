"""Start the parked maintenance simulation and perform one survey-pose move."""
from launch import LaunchDescription
from pathlib import Path
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.actions import Node, SetParameter
from launch_ros.substitutions import FindPackageShare


def include(package, filename, **arguments):
    path = PathJoinSubstitution([FindPackageShare(package), 'launch', filename])
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=arguments.items())


def generate_launch_description():
    execute = LaunchConfiguration('execute')
    server = LaunchConfiguration('target_server_id')
    dashboard_control = LaunchConfiguration('dashboard_control')
    return LaunchDescription([
        DeclareLaunchArgument('execute', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('target_server_id', default_value='rack_3_server_2'),
        DeclareLaunchArgument('dashboard_control', default_value='false',
                              choices=['true', 'false']),
        SetParameter(name='use_sim_time', value=True),
        include('datacenter_amr_description', 'maintenance_scene.launch.py',
                rack_pose_service='true', hdd_detector='false'),
        include('datacenter_moveit_config', 'move_group.launch.py'),
        Node(package='datacenter_vision_control', executable='status_light_detector',
             prefix=str(Path.home() / '.venv-bay-rfdetr/bin/python'), condition=IfCondition(execute),
             parameters=[{'target_server_id': server}], output='screen'),
        Node(package='datacenter_task_manager', executable='perception_pose', output='screen',
             parameters=[{'execute': ParameterValue(execute, value_type=bool),
                           'target_server_id': server}]),
        Node(package='datacenter_task_manager', executable='moveit_dashboard_gateway',
             condition=IfCondition(dashboard_control), output='screen',
             parameters=[{'use_sim_time': True,
                          'verify_gazebo_rack_pose': True}]),
    ])


# TODO 3 — Perception and coordinator. Add nodes to the launch description here.
# Include vision_coord for the active bay when implementing HDD jobs.






# TODO 4 — When integrating the dashboard, verify refreshing the UI never repeats the move.

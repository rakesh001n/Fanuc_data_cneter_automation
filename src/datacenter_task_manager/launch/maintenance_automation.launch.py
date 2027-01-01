"""Start a parked inspection or dashboard-controlled HDD simulation."""
from launch import LaunchDescription
from pathlib import Path
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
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
    dashboard_hdd = LaunchConfiguration('dashboard_hdd')
    bay_id = LaunchConfiguration('hdd_bay_id')
    bay_parameters = {'bay_id': ParameterValue(bay_id, value_type=int)}
    return LaunchDescription([
        DeclareLaunchArgument('execute', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('target_server_id', default_value='rack_3_server_2'),
        DeclareLaunchArgument('dashboard_control', default_value='false',
                              choices=['true', 'false']),
        DeclareLaunchArgument('dashboard_hdd', default_value='false',
                              choices=['true', 'false']),
        # The dashboard HDD workflow must be able to select the bay and use
        # the real MoveIt gateway before Prepare is issued.
        DeclareLaunchArgument('dashboard_inspection', default_value='true', choices=['true', 'false']),
        # This is the ArUco ID used by the terminal run, not the UI drive number.
        DeclareLaunchArgument('hdd_bay_id', default_value='1',
                              choices=[str(value) for value in range(24)]),
        SetParameter(name='use_sim_time', value=True),
        include('datacenter_amr_description', 'maintenance_scene.launch.py',
                rack_pose_service='true', hdd_detector=dashboard_hdd,
                hdd_demo=dashboard_hdd, bay_id=bay_id, selectable_bays=LaunchConfiguration('dashboard_inspection')),
        include('datacenter_moveit_config', 'move_group.launch.py'),
        # Reserve the simulated arm for HDD jobs in this mode. These are the
        # other two motion producers started by the dashboard launch.
        GroupAction(condition=UnlessCondition(dashboard_hdd), actions=[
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
        ]),
        Node(package='datacenter_vision_control', executable='vision_coord',
             condition=IfCondition(dashboard_hdd), parameters=[bay_parameters, {
                 'selectable_bays': ParameterValue(LaunchConfiguration('dashboard_inspection'), value_type=bool)
             }], output='screen'),
        Node(package='datacenter_task_manager', executable='hdd_dashboard_coordinator',
             condition=IfCondition(dashboard_hdd), parameters=[bay_parameters, {
                 'dashboard_inspection': ParameterValue(LaunchConfiguration('dashboard_inspection'), value_type=bool),
                 'target_server_id': server}], output='screen'),
    ])

"""One parked Gazebo scene for both on-demand dashboard workflows."""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, Shutdown, TimerAction
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def include(package, filename, **args):
    path = PathJoinSubstitution([FindPackageShare(package), 'launch', filename])
    return IncludeLaunchDescription(AnyLaunchDescriptionSource(path), launch_arguments=args.items())


def generate_launch_description():
    dashboard = LaunchConfiguration('dashboard_dir')
    bay = LaunchConfiguration('hdd_bay_id')
    return LaunchDescription([
        DeclareLaunchArgument('dashboard_dir', description='Absolute path to src/dashboard'),
        DeclareLaunchArgument('hdd_bay_id', default_value='1', choices=list(map(str, range(24)))),
        include('datacenter_task_manager', 'maintenance_automation.launch.py',
                dashboard_hdd='true', dashboard_inspection='true', hdd_bay_id=bay, rviz='false'),
        Node(package='datacenter_vision_control', executable='status_light_detector',
             prefix=str(Path.home() / '.venv-bay-rfdetr/bin/python'),
             # Keep the detector unfiltered. The ROS inspection coordinator
             # selects rack/server at run time; filtering here would make
             # every target except the launch-time default invisible.
             parameters=[{'use_sim_time': True, 'target_server_id': ''}],
             output='screen'),
        include('datacenter_moveit_config', 'moveit_rviz.launch.py'),
        # Let Gazebo and dashboard ROS services register before rosbridge
        # starts its service catalogue. Otherwise the browser can repeatedly
        # receive "service does not exist" during startup.
        TimerAction(period=8.0, actions=[
            include('rosbridge_server', 'rosbridge_websocket_launch.xml', address='127.0.0.1')
        ]),
        ExecuteProcess(cmd=['/usr/bin/python3', PathJoinSubstitution([dashboard, 'monitor', 'bridge.py']),
                            '--ros-args', '-p', ['bay_id:=', bay]], output='screen',
                       on_exit=Shutdown(reason='Monitoring bridge stopped')),
        ExecuteProcess(cmd=['node', 'scripts/dev.mjs', '--strictPort'],
                       cwd=PathJoinSubstitution([dashboard, 'frontend']), output='screen',
                       on_exit=Shutdown(reason='Frontend stopped')),
    ])

from pathlib import Path
from tempfile import TemporaryDirectory

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler,
)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from Dell_description.server_row import build_world


def make_scene(context):
    dell_share = Path(get_package_share_directory('Dell_description'))
    gazebo_share = Path(get_package_share_directory('gazebo_ros'))
    files = TemporaryDirectory(prefix='dell_server_row_')
    world_file = Path(files.name) / 'server_row.world'
    closeup = LaunchConfiguration('closeup').perform(context) == 'true'
    rack_indices = map(int, LaunchConfiguration('rack_indices').perform(context).split(','))
    world = build_world(
        dell_share, closeup=closeup, rack_indices=rack_indices,
        fault_indicators=LaunchConfiguration('fault_indicators').perform(context) == 'true',
    )
    world.write(world_file, encoding='utf-8', xml_declaration=True)

    def cleanup(context):
        files.cleanup()

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(gazebo_share / 'launch' / 'gazebo.launch.py')),
        launch_arguments={
            'world': str(world_file),
            'gui': LaunchConfiguration('gui'),
        }.items(),
    )
    return [RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
            gazebo]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('closeup', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('fault_indicators', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rack_indices', default_value='1,2,3,4,5'),
        OpaqueFunction(function=make_scene),
    ])

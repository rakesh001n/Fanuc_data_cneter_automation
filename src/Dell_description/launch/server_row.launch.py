from pathlib import Path
from tempfile import TemporaryDirectory
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler,
)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def make_scene(context):
    dell_share = Path(get_package_share_directory('Dell_description'))
    gazebo_share = Path(get_package_share_directory('gazebo_ros'))
    server = ET.fromstring(xacro.process_file(str(dell_share / 'urdf' / 'Dell.xacro')).toxml())

    # Keep the exported geometry and zero-position transforms. The display row
    # needs no controllers, and some CAD slider links have zero inertia.
    for tag in ('transmission', 'gazebo'):
        for element in server.findall(tag):
            server.remove(element)
    for joint in server.findall('joint'):
        if joint.get('type') == 'prismatic':
            joint.set('type', 'fixed')
            for tag in ('axis', 'limit', 'dynamics'):
                element = joint.find(tag)
                if element is not None:
                    joint.remove(element)
    ET.SubElement(ET.SubElement(server, 'gazebo'), 'static').text = 'true'

    # The spawn processes share one generated model; keep it alive until shutdown.
    files = TemporaryDirectory(prefix='dell_server_row_')
    model_file = Path(files.name) / 'server.urdf'
    ET.ElementTree(server).write(model_file, encoding='utf-8', xml_declaration=False)

    def cleanup(context):
        files.cleanup()

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(gazebo_share / 'launch' / 'gazebo.launch.py')),
        launch_arguments={
            'world': str(dell_share / 'worlds' / 'server_row.world'),
            'gui': LaunchConfiguration('gui'),
        }.items(),
    )
    servers = [
        Node(
            package='gazebo_ros', executable='spawn_entity.py', output='screen',
            arguments=['-entity', f'dell_server_{i + 1}', '-file', str(model_file),
                       '-x', f'{(i - 2) * 0.85:.2f}', '-y', '0', '-z', '0'],
        )
        for i in range(5)
    ]
    return [RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
            gazebo, *servers]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        OpaqueFunction(function=make_scene),
    ])

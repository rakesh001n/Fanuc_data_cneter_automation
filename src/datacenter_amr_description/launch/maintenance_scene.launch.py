from pathlib import Path
from tempfile import TemporaryDirectory

import xacro
import cv2
from xml.etree import ElementTree as ET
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
from launch_ros.substitutions import FindPackageShare

from Dell_description.server_row import build_world


def launch_setup(context):
    dell_share = Path(get_package_share_directory('Dell_description'))
    amr_share = Path(get_package_share_directory('datacenter_amr_description'))
    gazebo_share = Path(get_package_share_directory('gazebo_ros'))

    files = TemporaryDirectory(prefix='datacenter_maintenance_')
    world_file = Path(files.name) / 'maintenance.world'
    rack_index = int(LaunchConfiguration('rack_index').perform(context))
    world = build_world(dell_share, closeup=False, rack_indices=[rack_index])
    demo = LaunchConfiguration('hdd_demo').perform(context) == 'true'
    if demo:
        rack = world.find(f"world/model[@name='dell_server_{rack_index}']")
        plugin = ET.SubElement(rack, 'plugin', name='removable_bay', filename='libhdd_bay.so')
        for name, value in dict(button_joint='slot_01_Slider_2', carrier_joint='slot_01_Slider_42',
                                press='-0.004', release='-0.001', stroke='0.100', tolerance='0.003',
                                contact_assist='true', max_press_force='5.0').items():
            ET.SubElement(plugin, name).text = value
        # Visual-only fiducials in the component's CAD frame. They move with the links.
        for link, xyz, size, color in [
                ('slot_01_hdd_btn_1','0.0065 0 0.010','0.010 0.010 0.001','1 0 1 1'),
                ('slot_01_Hdd_1','0.040 0 0.072','0.023 0.013 0.001','1 1 0 1')]:
            visual = ET.SubElement(rack.find(f"link[@name='{link}']"), 'visual', name='fiducial_'+link)
            ET.SubElement(visual, 'pose').text = xyz+' 0 0 0'
            ET.SubElement(ET.SubElement(ET.SubElement(visual,'geometry'),'box'),'size').text = size
            mat = ET.SubElement(visual,'material')
            for channel in ('ambient','diffuse','emissive'): ET.SubElement(mat,channel).text = color

        def add_aruco_marker(link_name, marker_id, xyz, rpy='0 0 0'):
            """Add a small fixed, camera-visible ArUco board to a bay bezel."""
            link = rack.find(f"link[@name='{link_name}']")
            dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_1000)
            if hasattr(cv2.aruco, 'generateImageMarker'):
                bitmap = cv2.aruco.generateImageMarker(dictionary, marker_id, 120)
            else:
                bitmap = cv2.aruco.drawMarker(dictionary, marker_id, 120)
            cells, cell = 6, 0.008
            base = ET.SubElement(link, 'visual', name=f'aruco_{marker_id}_white')
            ET.SubElement(base, 'pose').text = xyz + ' ' + rpy
            ET.SubElement(ET.SubElement(ET.SubElement(base, 'geometry'), 'box'), 'size').text = '0.048 0.048 0.001'
            material = ET.SubElement(base, 'material')
            for channel in ('ambient', 'diffuse', 'emissive'):
                ET.SubElement(material, channel).text = '1 1 1 1'
            x, y, z = map(float, xyz.split())
            for row in range(cells):
                for col in range(cells):
                    if bitmap[(row * 120) // cells + 10, (col * 120) // cells + 10] >= 128:
                        continue
                    visual = ET.SubElement(link, 'visual', name=f'aruco_{marker_id}_{row}_{col}')
                    px = x + (col - 2.5) * cell
                    py = y + (row - 2.5) * cell
                    ET.SubElement(visual, 'pose').text = f'{px} {py} {z + 0.0007} {rpy}'
                    ET.SubElement(ET.SubElement(ET.SubElement(visual, 'geometry'), 'box'), 'size').text = f'{cell} {cell} 0.001'
                    material = ET.SubElement(visual, 'material')
                    for channel in ('ambient', 'diffuse', 'emissive'):
                        ET.SubElement(material, channel).text = '0 0 0 1'

        # The server links are merged during URDF-to-SDF conversion. Attach the
        # references to rack_base_link, which survives and is fixed to the rack.
        # These poses are the slot_01 bezel coordinates transformed through the
        # rack's fixed 90-degree mount rotation.
        add_aruco_marker('rack_base_link', 23, '-0.172 -0.250 0.53829', '1.57079632679 0 0')
        add_aruco_marker('rack_base_link', 24, '-0.084 -0.250 0.53829', '1.57079632679 0 0')
    world.write(world_file, encoding='utf-8', xml_declaration=True)

    amr_model = amr_share / 'urdf' / 'amr_crx.urdf.xacro'
    urdf = xacro.process_file(
        str(amr_model), mappings={'control_mode': 'gazebo', 'enable_rgbd': LaunchConfiguration('enable_rgbd').perform(context)}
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

    def controller_spawner(name):
        return Node(
            package='controller_manager',
            executable='spawner',
            output='screen',
            arguments=[name, '--controller-manager-timeout', '60'],
        )

    start_controllers = TimerAction(
        period=8.0,
        actions=[
            controller_spawner('joint_state_broadcaster'),
            controller_spawner('base_controller'),
            controller_spawner('arm_controller'),
            controller_spawner('gripper_controller'),
        ],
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

    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        gazebo,
        robot_state_publisher,
        spawn_amr,
        start_controllers,
        rviz,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('enable_rgbd', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('hdd_demo', default_value='false', choices=['true','false']),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rack_index', default_value='3', choices=['1', '2', '3', '4', '5']),
        DeclareLaunchArgument('amr_x', default_value='0.0'),
        DeclareLaunchArgument('amr_y', default_value='-0.55'),
        DeclareLaunchArgument('amr_yaw', default_value='1.57079632679'),
        OpaqueFunction(function=launch_setup),
    ])

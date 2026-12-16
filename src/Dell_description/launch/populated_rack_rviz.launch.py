from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import Shutdown
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('Dell_description'))
    model = (share / 'urdf' / 'populated_rack.urdf').read_text()
    topics = [(f'/{name}', f'/populated_rack/{name}') for name in
              ('robot_description', 'joint_states', 'tf', 'tf_static')]
    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(model, value_type=str)}],
             remappings=topics),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             remappings=topics),
        Node(package='rviz2', executable='rviz2', remappings=topics,
             arguments=['-d', str(share / 'config' / 'display.rviz'), '-f', 'rack_base_link'],
             on_exit=Shutdown(reason='Rack viewer closed')),
    ])

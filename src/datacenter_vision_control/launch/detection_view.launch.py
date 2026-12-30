"""Run the detector and display its annotated image in a separate window."""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # ROS console scripts have a fixed shebang. Use the active Python for local weights.
    prefix = 'python3' if os.getenv('RFDETR_WEIGHTS') else ''
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('bay_id', default_value='6',
                              choices=[str(value) for value in range(24)]),
        Node(package='datacenter_vision_control', executable='bay_yolo_detector',
             parameters=[{
                 'use_sim_time': LaunchConfiguration('use_sim_time'),
                 'bay_id': ParameterValue(LaunchConfiguration('bay_id'), value_type=int),
             }],
             prefix=prefix, output='screen', on_exit=Shutdown()),
        Node(package='rqt_image_view', executable='rqt_image_view',
             parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
             arguments=['/bay/annotated'], on_exit=Shutdown()),
    ])

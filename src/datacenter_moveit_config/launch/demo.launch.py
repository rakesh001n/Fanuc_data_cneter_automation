from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_demo_launch


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder("datacenter_amr_crx3ia", package_name="datacenter_moveit_config").to_moveit_configs()
    # The standalone fake robot has no Gazebo clock.
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        generate_demo_launch(moveit_config),
    ])

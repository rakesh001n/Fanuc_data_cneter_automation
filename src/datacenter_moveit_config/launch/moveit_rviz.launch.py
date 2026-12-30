from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetParameter
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_moveit_rviz_launch


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder("datacenter_amr_crx3ia", package_name="datacenter_moveit_config").to_moveit_configs()
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true", choices=["true", "false"]),
        SetParameter(name="use_sim_time", value=LaunchConfiguration("use_sim_time")),
        *generate_moveit_rviz_launch(moveit_config).entities,
    ])

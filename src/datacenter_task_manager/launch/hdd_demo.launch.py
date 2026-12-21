from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def launch_demo(context):
    enable_rgbd = LaunchConfiguration('enable_rgbd').perform(context)
    amr = get_package_share_path('datacenter_amr_description')
    moveit = (MoveItConfigsBuilder('datacenter_amr_crx3ia', package_name='datacenter_moveit_config')
              .robot_description(file_path=str(amr/'urdf/amr_crx.urdf.xacro'), mappings={'enable_rgbd': enable_rgbd})
              .planning_pipelines(pipelines=['ompl']).to_moveit_configs())
    clock = {'use_sim_time':True}
    return [
        SetEnvironmentVariable('PYTHONNOUSERSITE','1'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(amr/'launch/maintenance_scene.launch.py')),
            launch_arguments={'gui':LaunchConfiguration('gui'),'enable_rgbd': enable_rgbd,'hdd_demo':'true','rviz':'false','amr_y':'-0.83'}.items()),
        Node(package='moveit_ros_move_group', executable='move_group', output='screen', parameters=[moveit.to_dict(),clock]),
        Node(package='datacenter_task_manager', executable='vision', parameters=[clock, {'target_slot':LaunchConfiguration('target_slot')}],output='screen'),
        Node(package='datacenter_task_manager', executable='service_hdd', parameters=[clock,LaunchConfiguration('task_config')],output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('enable_rgbd', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('target_slot', default_value='slot_01_bay_1'),
        DeclareLaunchArgument('task_config', default_value=str(get_package_share_path('datacenter_task_manager')/'config/demo.yaml')),
        OpaqueFunction(function=launch_demo),
    ])

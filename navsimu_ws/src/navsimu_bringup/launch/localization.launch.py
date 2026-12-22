"""Start the cuVSLAM Multisensor adapter (only localization authority)."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    map_save_dir = LaunchConfiguration('map_save_dir')
    params = PathJoinSubstitution([FindPackageShare('navsimu_bringup'), 'config', 'cuvslam.yaml'])
    return LaunchDescription(
        [
            DeclareLaunchArgument('use_sim_time', default_value='true'),
            DeclareLaunchArgument(
                'map_save_dir',
                default_value='runs/phase0',
                description='Directory under which cuvslam_map/ is saved by /navsimu/localization/save_map',
            ),
            Node(
                package='navsimu_explorer',
                executable='cuvslam_adapter',
                name='cuvslam_adapter',
                output='screen',
                parameters=[params, {'use_sim_time': use_sim_time, 'map_save_dir': map_save_dir}],
            ),
        ]
    )

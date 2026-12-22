"""Start the custom occupancy mapper (LiDAR -> /map in the cuVSLAM map frame)."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    params = PathJoinSubstitution([FindPackageShare('navsimu_bringup'), 'config', 'mapper.yaml'])
    return LaunchDescription(
        [
            DeclareLaunchArgument('use_sim_time', default_value='true'),
            Node(
                package='navsimu_explorer',
                executable='occupancy_mapper',
                name='occupancy_mapper',
                output='screen',
                parameters=[params, {'use_sim_time': use_sim_time}],
            ),
        ]
    )

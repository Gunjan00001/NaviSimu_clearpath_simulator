"""Start the exploration mission node (frontier planner + mission FSM + map saving)."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    run_dir = LaunchConfiguration('run_dir')
    time_limit_s = LaunchConfiguration('time_limit_s')
    params = PathJoinSubstitution([FindPackageShare('navsimu_bringup'), 'config', 'navsimu.yaml'])
    return LaunchDescription(
        [
            DeclareLaunchArgument('use_sim_time', default_value='true'),
            DeclareLaunchArgument('run_dir', description='Output directory for maps, trajectory.csv, summary.json'),
            DeclareLaunchArgument('time_limit_s', default_value='1800.0'),
            Node(
                package='navsimu_explorer',
                executable='mission_node',
                name='mission_node',
                output='screen',
                parameters=[
                    params,
                    {
                        'use_sim_time': use_sim_time,
                        'run_dir': run_dir,
                        'time_limit_s': time_limit_s,
                    },
                ],
            ),
        ]
    )

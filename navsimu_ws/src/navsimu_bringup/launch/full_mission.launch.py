"""Launch the complete NaviSimu warehouse mission.

Includes the simulator, cuVSLAM adapter, occupancy mapper, Nav2 + safety chain,
and exploration mission. With record_eval:=true it also starts the evaluation-only
recording pieces; the robot stack itself never subscribes to those topics.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _include(package: str, launch_file: str, launch_arguments: dict, **kwargs):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare(package), 'launch', launch_file])
        ),
        launch_arguments=launch_arguments.items(),
        **kwargs,
    )


def generate_launch_description():
    world = LaunchConfiguration('world')
    headless = LaunchConfiguration('headless')
    seed = LaunchConfiguration('seed')
    run_dir = LaunchConfiguration('run_dir')
    time_limit_s = LaunchConfiguration('time_limit_s')
    record_eval = LaunchConfiguration('record_eval')

    return LaunchDescription(
        [
            DeclareLaunchArgument('world', default_value='warehouse'),
            DeclareLaunchArgument('headless', default_value='true'),
            DeclareLaunchArgument('seed', default_value='11'),
            DeclareLaunchArgument('run_dir', description='Run output directory (maps, summary, cuvslam map)'),
            DeclareLaunchArgument('time_limit_s', default_value='1800.0'),
            DeclareLaunchArgument('record_eval', default_value='false'),
            _include(
                'navsimu_bringup',
                'sim.launch.py',
                {'world': world, 'headless': headless, 'seed': seed},
            ),
            _include(
                'navsimu_bringup',
                'localization.launch.py',
                {'use_sim_time': 'true', 'map_save_dir': run_dir},
            ),
            _include('navsimu_bringup', 'mapping.launch.py', {'use_sim_time': 'true'}),
            _include('navsimu_bringup', 'navigation.launch.py', {'use_sim_time': 'true'}),
            _include(
                'navsimu_bringup',
                'exploration.launch.py',
                {'use_sim_time': 'true', 'run_dir': run_dir, 'time_limit_s': time_limit_s},
            ),
            _include(
                'navsimu_bringup',
                'eval_recording.launch.py',
                {'world': world},
                condition=IfCondition(record_eval),
            ),
            Node(
                package='navsimu_eval',
                executable='ground_truth_recorder',
                name='ground_truth_recorder',
                output='screen',
                condition=IfCondition(record_eval),
                parameters=[
                    {
                        'use_sim_time': True,
                        'run_dir': run_dir,
                        'spawn_x': 0.0,
                        'spawn_y': 0.0,
                        'spawn_yaw': 0.0,
                    }
                ],
            ),
        ]
    )

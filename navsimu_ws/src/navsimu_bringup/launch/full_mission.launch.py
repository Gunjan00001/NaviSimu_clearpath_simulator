"""Launch the complete NaviSimu warehouse mission.

Includes the simulator, cuVSLAM adapter, occupancy mapper, Nav2 + safety chain,
and exploration mission. With record_eval:=true it also starts the evaluation-only
recording pieces; the robot stack itself never subscribes to those topics.

Usage (from the repository root, after sourcing navsimu_ws/install/setup.bash):
  ros2 launch navsimu_bringup full_mission.launch.py headless:=true seed:=11 \
      run_dir:=runs/smoke-1 time_limit_s:=45.0 record_eval:=true
"""

from __future__ import annotations

import os

import yaml
from ament_index_python.packages import get_package_share_directory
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


def _bringup_cfg():
    path = os.path.join(get_package_share_directory('navsimu_bringup'), 'config', 'bringup.yaml')
    with open(path, 'r', encoding='utf-8') as handle:
        return yaml.safe_load(handle) or {}


def generate_launch_description():
    cfg = _bringup_cfg()
    spawn = cfg.get('spawn', {})

    world = LaunchConfiguration('world')
    headless = LaunchConfiguration('headless')
    seed = LaunchConfiguration('seed')
    x = LaunchConfiguration('x')
    y = LaunchConfiguration('y')
    yaw = LaunchConfiguration('yaw')
    run_dir = LaunchConfiguration('run_dir')
    time_limit_s = LaunchConfiguration('time_limit_s')
    record_eval = LaunchConfiguration('record_eval')
    setup_path = LaunchConfiguration('setup_path')

    return LaunchDescription(
        [
            DeclareLaunchArgument('world', default_value=str(cfg.get('world', 'warehouse'))),
            DeclareLaunchArgument('headless', default_value='true', choices=['true', 'false']),
            DeclareLaunchArgument('seed', default_value=str(cfg.get('seed', 11))),
            DeclareLaunchArgument('x', default_value=str(spawn.get('x', 0.0))),
            DeclareLaunchArgument('y', default_value=str(spawn.get('y', 0.0))),
            DeclareLaunchArgument('yaw', default_value=str(spawn.get('yaw', 0.0))),
            DeclareLaunchArgument(
                'run_dir',
                default_value='runs/full_mission',
                description='Run output directory (maps, trajectory, summary, cuvslam_map)',
            ),
            DeclareLaunchArgument('time_limit_s', default_value='1800.0'),
            DeclareLaunchArgument('record_eval', default_value='false', choices=['true', 'false']),
            DeclareLaunchArgument(
                'setup_path',
                default_value='',
                description='Per-run Clearpath setup directory (default: repo-local clearpath_setup)',
            ),
            _include(
                'navsimu_bringup',
                'sim.launch.py',
                {
                    'world': world, 'headless': headless, 'seed': seed, 'x': x, 'y': y, 'yaw': yaw,
                    'setup_path': setup_path,
                },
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
                {'robot_name': str(spawn.get('robot_name', 'robot')), 'use_sim_time': 'true'},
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
                        'spawn_x': x,
                        'spawn_y': y,
                        'spawn_yaw': yaw,
                    }
                ],
            ),
        ]
    )

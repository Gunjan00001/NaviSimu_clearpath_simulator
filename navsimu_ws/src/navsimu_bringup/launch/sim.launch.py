"""Warehouse simulation with canonical NaviSimu topics.

This wrapper starts clearpath_gz's simulation launch and relays Clearpath's
generated sensor topics to the canonical /navsimu/... contract.

RUNTIME-UNVERIFIED (Task 1, Ubuntu host): confirm the generated topic names
below and the depth encoding with `ros2 topic list` / check_contract.py.
The upstream clearpath_gz wrapper does not expose Gazebo's --seed flag; seed
forwarding is resolved in Task 1 on the runtime host.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    world = LaunchConfiguration('world')
    headless = LaunchConfiguration('headless')
    setup_path = LaunchConfiguration('setup_path')
    x = LaunchConfiguration('x')
    y = LaunchConfiguration('y')
    z = LaunchConfiguration('z')
    yaw = LaunchConfiguration('yaw')

    clearcpath_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('clearpath_gz'), 'launch', 'simulation.launch.py'])
        ),
        launch_arguments={
            'world': world,
            'headless': headless,
            'setup_path': setup_path,
            'use_sim_time': 'true',
            'rviz': 'false',
            'x': x,
            'y': y,
            'z': z,
            'yaw': yaw,
        }.items(),
    )

    # Relays: Clearpath sensor topics (empty robot namespace) -> NaviSimu canonical topics.
    relays = [
        ('relay_scan', '/sensors/lidar2d_0/scan', '/navsimu/scan'),
        ('relay_rgb', '/sensors/camera_0/color/image', '/navsimu/camera/rgb'),
        ('relay_camera_info', '/sensors/camera_0/color/camera_info', '/navsimu/camera/info'),
        ('relay_depth', '/sensors/camera_0/depth/image', '/navsimu/camera/depth'),
        ('relay_imu', '/sensors/imu_0/data_raw', '/navsimu/imu'),
        ('relay_wheel_odom', '/platform/odom/filtered', '/navsimu/wheel_odom'),
    ]
    relay_nodes = [
        Node(
            package='topic_tools',
            executable='relay',
            name=name,
            output='screen',
            arguments=[src, dst],
        )
        for name, src, dst in relays
    ]

    return LaunchDescription(
        [
            DeclareLaunchArgument('world', default_value='warehouse'),
            DeclareLaunchArgument('headless', default_value='false'),
            DeclareLaunchArgument('seed', default_value='11'),
            DeclareLaunchArgument(
                'setup_path',
                default_value='clearpath_setup/',
                description='Repo-local Clearpath setup directory containing robot.yaml',
            ),
            DeclareLaunchArgument('x', default_value='0.0'),
            DeclareLaunchArgument('y', default_value='0.0'),
            DeclareLaunchArgument('z', default_value='0.15'),
            DeclareLaunchArgument('yaw', default_value='0.0'),
            clearcpath_sim,
            *relay_nodes,
        ]
    )

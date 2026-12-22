"""Nav2 + twist_mux + collision monitor for the NaviSimu warehouse robot.

Only nav2_collision_monitor publishes /cmd_vel. Nav2 controller and behavior
servers publish /navsimu/cmd_vel_nav; mission recovery publishes
/navsimu/cmd_vel_recovery; twist_mux arbitrates to /navsimu/cmd_vel_mux.
lifecycle_manager_navigation starts with autostart: false; nav2_startup_gate
calls STARTUP once localization is TRACKING and map->base_link TF plus /map
exist (avoids activation blocking on TF during simultaneous startup).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    nav2_params = PathJoinSubstitution(
        [FindPackageShare('navsimu_bringup'), 'config', 'nav2_params.yaml']
    )
    twist_mux_params = PathJoinSubstitution(
        [FindPackageShare('navsimu_bringup'), 'config', 'twist_mux.yaml']
    )
    common_params = [nav2_params, {'use_sim_time': use_sim_time}]
    tf_remaps = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        parameters=common_params,
        remappings=tf_remaps + [('cmd_vel', '/navsimu/cmd_vel_nav')],
    )
    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=common_params,
        remappings=tf_remaps,
    )
    behavior_server = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        output='screen',
        parameters=common_params,
        remappings=tf_remaps + [('cmd_vel', '/navsimu/cmd_vel_nav')],
    )
    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=common_params,
        remappings=tf_remaps,
    )
    collision_monitor = Node(
        package='nav2_collision_monitor',
        executable='collision_monitor',
        name='collision_monitor',
        output='screen',
        parameters=common_params,
        remappings=tf_remaps,
    )
    twist_mux = Node(
        package='twist_mux',
        executable='twist_mux',
        name='twist_mux',
        output='screen',
        parameters=[twist_mux_params, {'use_sim_time': use_sim_time}],
        remappings=[('cmd_vel_out', '/navsimu/cmd_vel_mux')],
    )
    startup_gate = Node(
        package='navsimu_bringup',
        executable='nav2_startup_gate.py',
        name='nav2_startup_gate',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )
    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[nav2_params, {'use_sim_time': use_sim_time}],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'use_sim_time',
                default_value='true',
                description='Use the Gazebo /clock simulation time',
            ),
            twist_mux,
            controller_server,
            planner_server,
            behavior_server,
            bt_navigator,
            collision_monitor,
            lifecycle_manager,
            startup_gate,
        ]
    )

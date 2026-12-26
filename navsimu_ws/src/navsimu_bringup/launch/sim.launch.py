"""Warehouse simulation with canonical NaviSimu topics.

Starts the clearpath_simulator stack for the J100 configured in config/robot.yaml
and exposes the canonical /navsimu/... sensor topics:

  * Gazebo Harmonic with the warehouse world + Contact system plugin (the world
    is copied inside the repo and patched; clearpath_gz is never edited);
  * the robot is spawned after running the pinned Clearpath generators and after
    the NaviSimu overlay (10 Hz 360 deg LiDAR, 100 Hz IMU, contact sensors) is
    appended to the generated robot.urdf.xacro;
  * `seed` (nonzero integer) is forwarded to `gz sim --seed`;
  * topic relays/bridges publish /navsimu/camera/{rgb,depth,info}, /navsimu/imu,
    /navsimu/scan, /navsimu/wheel_odom.

Generated Clearpath files are written to the repo-local setup directory
(default: clearpath_setup/ under the current working directory, git-ignored).
Run from the repository root.  RUNTIME-UNVERIFIED on the authoring host (see
failure.md TEST-0004 / TEST-0006); confirm topic names and the seed flag on the
Ubuntu 24.04 runtime host with scripts/check_contract.py.
"""

from __future__ import annotations

import os
import shutil

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node

PACKAGE = 'navsimu_bringup'


def _load_yaml(path):
    with open(path, 'r', encoding='utf-8') as handle:
        return yaml.safe_load(handle) or {}


def _value(context, name):
    return LaunchConfiguration(name).perform(context)


def _launch_setup(context, *args, **kwargs):
    pkg_navsimu = get_package_share_directory(PACKAGE)
    with open(os.path.join(pkg_navsimu, 'config', 'bringup.yaml'), 'r', encoding='utf-8') as handle:
        cfg = yaml.safe_load(handle) or {}
    spawn_cfg = cfg.get('spawn', {})

    robot_name = str(spawn_cfg.get('robot_name', 'robot'))
    world_value = _value(context, 'world').strip()
    headless = _value(context, 'headless').strip().lower() == 'true'
    x = _value(context, 'x')
    y = _value(context, 'y')
    yaw = _value(context, 'yaw')
    z = str(spawn_cfg.get('z', 0.15))
    rtf_text = _value(context, 'real_time_factor').strip()
    try:
        real_time_factor = float(rtf_text)
    except ValueError as exc:
        raise RuntimeError(
            f'sim.launch.py: real_time_factor must be a number in (0, 1], got {rtf_text!r}'
        ) from exc
    if not (0.0 < real_time_factor <= 1.0):
        raise RuntimeError(
            f'sim.launch.py: real_time_factor must be in (0, 1], got {real_time_factor!r}'
        )

    seed_text = _value(context, 'seed').strip()
    try:
        seed = int(seed_text)
    except ValueError as exc:
        raise RuntimeError(f'sim.launch.py: seed must be a nonzero integer, got {seed_text!r}') from exc
    if seed == 0:
        raise RuntimeError('sim.launch.py: seed must be a nonzero integer (0 means random to Gazebo)')

    pkg_clearpath_gz = get_package_share_directory('clearpath_gz')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    overlay_script = os.path.join(get_package_prefix(PACKAGE), 'lib', PACKAGE, 'attach_overlay.py')
    ensure_controllers_script = os.path.join(
        get_package_prefix(PACKAGE), 'lib', PACKAGE, 'ensure_controllers.py'
    )
    bringup_yaml = os.path.join(pkg_navsimu, 'config', 'bringup.yaml')

    # Repo-local Clearpath setup directory (generated files stay in the repo).
    setup_arg = _value(context, 'setup_path').strip()
    setup_path = setup_arg or 'clearpath_setup'
    setup_path = os.path.abspath(setup_path)
    os.makedirs(setup_path, exist_ok=True)
    setup_worlds = os.path.join(setup_path, 'worlds')
    os.makedirs(setup_worlds, exist_ok=True)
    # config/robot.yaml in this package is authoritative; refresh the staged copy.
    shutil.copyfile(
        os.path.join(pkg_navsimu, 'config', 'robot.yaml'),
        os.path.join(setup_path, 'robot.yaml'),
    )

    # Locate the world SDF (a clearpath_gz world name or an absolute .sdf path).
    if os.path.isfile(world_value):
        source_world = world_value
        world_name = os.path.splitext(os.path.basename(world_value))[0]
    else:
        source_world = os.path.join(pkg_clearpath_gz, 'worlds', f'{world_value}.sdf')
        world_name = world_value
    if not os.path.isfile(source_world):
        raise RuntimeError(f'sim.launch.py: world SDF not found: {source_world}')

    # Copy the world inside the repo and load the Contact system plugin so
    # contact sensors on the robot publish on /navsimu/contacts_gz.  The plugin
    # is appended at the END of the world's plugin list (before </world>): the
    # robot is spawned at runtime by UserCommands, and the Contact system must
    # run after UserCommands in the same PreUpdate pass to see the new
    # ContactSensor components (otherwise they are missed once "new" flags clear).
    with open(source_world, 'r', encoding='utf-8') as handle:
        world_sdf = handle.read()
    if 'libgz-sim-contact-system.so' not in world_sdf:
        world_close = world_sdf.rfind('</world>')
        if world_close < 0:
            raise RuntimeError(f'sim.launch.py: no </world> element in {source_world}')
        contact_plugin = (
            '    <plugin filename="libgz-sim-contact-system.so" '
            'name="gz::sim::systems::Contact"/>\n'
        )
        world_sdf = world_sdf[:world_close] + contact_plugin + world_sdf[world_close:]
    import importlib.util

    visuals_path = os.path.join(get_package_prefix(PACKAGE), 'lib', PACKAGE, 'solid_visuals.py')
    if os.path.isfile(visuals_path):
        spec = importlib.util.spec_from_file_location('navsimu_solid_visuals', visuals_path)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        texture_uris = mod.write_feature_textures(setup_worlds, 24)
        world_sdf = mod.add_solid_shelf_visuals(world_sdf, texture_uris=texture_uris)
        world_sdf = mod.cap_real_time_factor(world_sdf, real_time_factor)

    patched_world = os.path.join(setup_worlds, f'{world_name}_navsimu.sdf')
    with open(patched_world, 'w', encoding='utf-8') as handle:
        handle.write(world_sdf)

    # GUI config copied from clearpath_gz, with teleop pointed at /cmd_vel.
    if headless:
        mode_option = ' -s --headless-rendering'
    else:
        with open(os.path.join(pkg_clearpath_gz, 'config', 'gui.config'), 'r', encoding='utf-8') as handle:
            gui_config = handle.read()
        gui_config = gui_config.replace(
            '<plugin filename="Teleop">',
            '<plugin filename="Teleop">\n    <topic>/cmd_vel</topic>',
        )
        gui_config_path = os.path.join(setup_path, 'gui.config')
        with open(gui_config_path, 'w', encoding='utf-8') as handle:
            handle.write(gui_config)
        mode_option = f' --gui-config "{gui_config_path}"'

    # ros_gz_sim runs gz through a shell; quote the world path (it may contain spaces).
    gz_args = f'"{patched_world}" -r -v 1{mode_option} --seed {seed}'

    packages_paths = [
        os.path.join(p, 'share')
        for p in os.environ.get('AMENT_PREFIX_PATH', '').split(':') if p
    ]
    gz_resource_path = os.pathsep.join([
        os.path.join(pkg_clearpath_gz, 'worlds'),
        os.path.join(pkg_clearpath_gz, 'meshes'),
        setup_worlds,
    ] + packages_paths)
    set_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH', value=gz_resource_path)

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': gz_args,
            'on_exit_shutdown': 'true',
        }.items(),
    )
    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='clock_bridge',
        output='screen',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
    )

    # --- Clearpath generation chain (mirrors clearpath_gz/robot_spawn.launch.py) ---
    generate_description = Node(
        package='clearpath_generator_common',
        executable='generate_description',
        name='generate_description',
        output='screen',
        arguments=['-s', setup_path],
    )
    generate_launch = Node(
        package='clearpath_generator_gz',
        executable='generate_launch',
        name='generate_launch',
        output='screen',
        arguments=['-s', setup_path],
    )
    generate_param = Node(
        package='clearpath_generator_gz',
        executable='generate_param',
        name='generate_param',
        output='screen',
        arguments=['-s', setup_path],
    )
    attach_overlay = ExecuteProcess(
        cmd=['python3', overlay_script, '--setup-path', setup_path, '--config', bringup_yaml],
        name='navsimu_attach_overlay',
        output='screen',
    )

    # --- Spawn group (deferred until the overlay is in robot.urdf.xacro) ---
    prefix = f'/world/{world_name}/model/{robot_name}/link/base_link/sensor/'
    platform_service = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([setup_path, 'platform', 'launch', 'platform-service.launch.py'])
        ),
        launch_arguments={'prefix': prefix}.items(),
    )
    sensors_service = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([setup_path, 'sensors', 'launch', 'sensors-service.launch.py'])
        ),
        launch_arguments={'prefix': prefix}.items(),
    )
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_robot',
        output='screen',
        arguments=[
            '-name', robot_name,
            '-x', x, '-y', y, '-z', z, '-Y', yaw,
            '-topic', 'robot_description',
        ],
    )

    handlers = [
        RegisterEventHandler(OnProcessExit(
            target_action=generate_description, on_exit=[generate_launch])),
        RegisterEventHandler(OnProcessExit(
            target_action=generate_launch, on_exit=[generate_param])),
        RegisterEventHandler(OnProcessExit(
            target_action=generate_param, on_exit=[attach_overlay])),
        RegisterEventHandler(OnProcessExit(
            target_action=attach_overlay,
            on_exit=[platform_service, sensors_service, spawn_robot])),
    ]

    # --- Canonical topic layer ------------------------------------------------
    # Camera, overlay IMU and overlay LiDAR are bridged straight from their
    # Gazebo topics (independent of Clearpath's generated sensor bridge names);
    # wheel odometry is relayed from the diff-drive controller topic.
    rgb_bridge = Node(
        package='ros_gz_image',
        executable='image_bridge',
        name='navsimu_rgb_bridge',
        output='screen',
        arguments=['/sensors/camera_0/image'],
        remappings=[('/sensors/camera_0/image', '/navsimu/camera/rgb')],
        parameters=[{'use_sim_time': True}],
    )
    depth_bridge = Node(
        package='ros_gz_image',
        executable='image_bridge',
        name='navsimu_depth_bridge',
        output='screen',
        arguments=['/sensors/camera_0/depth_image'],
        remappings=[('/sensors/camera_0/depth_image', '/navsimu/camera/depth')],
        parameters=[{'use_sim_time': True}],
    )
    camera_info_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='navsimu_camera_info_bridge',
        output='screen',
        arguments=[
            '/sensors/camera_0/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ],
        remappings=[('/sensors/camera_0/camera_info', '/navsimu/camera/info')],
        parameters=[{'use_sim_time': True}],
    )
    scan_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='navsimu_scan_bridge',
        output='screen',
        arguments=['/navsimu/scan_gz@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'],
        remappings=[('/navsimu/scan_gz', '/navsimu/scan')],
        parameters=[{'use_sim_time': True}],
    )
    imu_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='navsimu_imu_bridge',
        output='screen',
        arguments=['/navsimu/imu_gz@sensor_msgs/msg/Imu[gz.msgs.IMU'],
        remappings=[('/navsimu/imu_gz', '/navsimu/imu')],
        parameters=[{'use_sim_time': True}],
    )
    wheel_odom_relay = Node(
        package='topic_tools',
        executable='relay',
        name='relay_wheel_odom',
        output='screen',
        arguments=['/platform/odom', '/navsimu/wheel_odom'],
        parameters=[{'use_sim_time': True}],
    )

    ensure_controllers = ExecuteProcess(
        cmd=['python3', ensure_controllers_script],
        name='ensure_controllers',
        output='screen',
    )

    return [
        set_resource_path,
        gz_sim,
        clock_bridge,
        ensure_controllers,
        *handlers,
        # Only the first generator is a top-level action; the rest are triggered
        # through the OnProcessExit chain above (an action may be visited once).
        generate_description,
        rgb_bridge,
        depth_bridge,
        camera_info_bridge,
        scan_bridge,
        imu_bridge,
        wheel_odom_relay,
    ]


def generate_launch_description():
    pkg_navsimu = get_package_share_directory(PACKAGE)
    with open(os.path.join(pkg_navsimu, 'config', 'bringup.yaml'), 'r', encoding='utf-8') as handle:
        cfg = yaml.safe_load(handle) or {}
    spawn_cfg = cfg.get('spawn', {})
    arguments = [
        DeclareLaunchArgument('world', default_value=str(cfg.get('world', 'warehouse'))),
        DeclareLaunchArgument(
            'headless', default_value=str(cfg.get('headless', False)).lower(),
            choices=['true', 'false'],
        ),
        DeclareLaunchArgument(
            'seed', default_value=str(cfg.get('seed', 11)),
            description='Nonzero integer random seed forwarded to gz sim --seed',
        ),
        DeclareLaunchArgument('x', default_value=str(spawn_cfg.get('x', 0.0))),
        DeclareLaunchArgument('y', default_value=str(spawn_cfg.get('y', 0.0))),
        DeclareLaunchArgument('yaw', default_value=str(spawn_cfg.get('yaw', 0.0))),
        DeclareLaunchArgument(
            'real_time_factor',
            default_value=str((cfg.get('simulation') or {}).get('real_time_factor', 1.0)),
            description='Gazebo physics wall-clock cap in (0, 1]; see config/bringup.yaml',
        ),
        DeclareLaunchArgument(
            'setup_path', default_value='',
            description='Clearpath setup directory (default: repo-local clearpath_setup)',
        ),
    ]
    return LaunchDescription(arguments + [OpaqueFunction(function=_launch_setup)])

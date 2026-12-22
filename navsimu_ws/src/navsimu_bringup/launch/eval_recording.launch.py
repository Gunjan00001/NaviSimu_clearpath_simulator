"""Evaluation-only bridges for ground-truth pose and contact events.

Never included by sim.launch.py.  Only navsimu_eval's recorder subscribes to the
output topics.  Bridges:

  * Gazebo PosePublisher topic /model/<robot>/pose (gz.msgs.Pose_V, already
    published because the Clearpath URDF loads gz::sim::systems::PosePublisher)
    -> /navsimu/ground_truth/pose_v (tf2_msgs/TFMessage)
    -> pose_info_relay -> /navsimu/ground_truth/pose (geometry_msgs/PoseStamped,
    world frame, robot model pose = base_link pose since base_link is the root
    link at the model origin);
  * Gazebo contact sensor topic /navsimu/contacts_gz (gz.msgs.Contacts, from the
    bring-up overlay contact sensors) -> /navsimu/contacts_raw
    -> contacts_filter (drops resting wheel-ground contacts)
    -> /navsimu/contacts (ros_gz_interfaces/Contacts, obstacle contacts only).

RUNTIME-UNVERIFIED on the authoring host; confirm on the Ubuntu runtime host
(failure.md TEST-0006): /navsimu/ground_truth/pose matches the spawn pose at
start and /navsimu/contacts publishes when the robot is driven into a wall.
"""

from __future__ import annotations

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    robot_name = LaunchConfiguration('robot_name').perform(context).strip() or 'robot'
    contacts_topic = LaunchConfiguration('contacts_topic').perform(context).strip()
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).strip().lower() == 'true'

    pose_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='eval_ground_truth_pose_bridge',
        output='screen',
        arguments=[f'/model/{robot_name}/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'],
        remappings=[(f'/model/{robot_name}/pose', '/navsimu/ground_truth/pose_v')],
        parameters=[{'use_sim_time': use_sim_time}],
    )
    pose_relay = Node(
        package='navsimu_eval',
        executable='pose_info_relay',
        name='eval_pose_info_relay',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'pose_info_topic': '/navsimu/ground_truth/pose_v',
            'robot_frame': robot_name,
        }],
    )
    contacts_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='eval_contacts_bridge',
        output='screen',
        arguments=[f'{contacts_topic}@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts'],
        remappings=[(contacts_topic, '/navsimu/contacts_raw')],
        parameters=[{'use_sim_time': use_sim_time}],
    )
    contacts_filter = Node(
        package='navsimu_eval',
        executable='contacts_filter',
        name='contacts_filter',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'input_topic': '/navsimu/contacts_raw',
            'output_topic': '/navsimu/contacts',
        }],
    )
    return [pose_bridge, pose_relay, contacts_bridge, contacts_filter]


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument(
            'robot_name', default_value='robot',
            description='Gazebo model name; options/model/<robot_name>/pose is bridged'),
        DeclareLaunchArgument(
            'contacts_topic', default_value='/navsimu/contacts_gz',
            description='Gazebo topic published by the bring-up overlay contact sensors'),
        DeclareLaunchArgument('use_sim_time', default_value='true', choices=['true', 'false']),
    ]
    return LaunchDescription(arguments + [OpaqueFunction(function=_launch_setup)])

"""Evaluation-only bridges for ground-truth pose and contact events.

Never include this from sim.launch.py. Only navsimu_eval's recorder subscribes
to the output topics. RUNTIME-UNVERIFIED (Task 1): confirm Gazebo topic names,
the robot_frame value, and the contact sensor topic on the Ubuntu host.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    world = LaunchConfiguration('world')
    robot_frame = LaunchConfiguration('robot_frame')
    contacts_topic = LaunchConfiguration('contacts_topic')
    pose_topic = PythonExpression(["'/world/' + '", world, "' + '/pose/info'"])

    pose_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='eval_pose_info_bridge',
        output='screen',
        arguments=[PythonExpression(["'", pose_topic, "@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'"])],
    )
    pose_relay = Node(
        package='navsimu_eval',
        executable='pose_info_relay',
        name='eval_pose_info_relay',
        output='screen',
        parameters=[{'world': world, 'robot_frame': robot_frame, 'pose_info_topic': pose_topic}],
    )
    contacts_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='eval_contacts_bridge',
        output='screen',
        arguments=[PythonExpression(["'", contacts_topic, "@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts'"])],
        remappings=[(contacts_topic, '/navsimu/contacts')],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument('world', default_value='warehouse'),
            DeclareLaunchArgument(
                'robot_frame',
                default_value='robot',
                description='child_frame_id of the robot base pose in Gazebo pose/info',
            ),
            DeclareLaunchArgument(
                'contacts_topic',
                default_value='/world/warehouse/model/robot/link/base_link/sensor/contact/contact',
                description='Gazebo contact sensor topic (Task 1 runtime value)',
            ),
            pose_bridge,
            pose_relay,
            contacts_bridge,
        ]
    )

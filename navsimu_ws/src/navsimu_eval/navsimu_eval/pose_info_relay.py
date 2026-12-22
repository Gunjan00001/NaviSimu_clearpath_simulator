"""Evaluation-only relay: robot pose TFMessage -> /navsimu/ground_truth/pose.

Subscribes to the ROS view of Gazebo's PosePublisher output for the robot model
(/model/<robot>/pose bridged as tf2_msgs/TFMessage on an internal topic).  The
model entry has child_frame_id == robot model name and carries the model's world
pose, which equals base_link in world coordinates for the Clearpath robot.
Publishes geometry_msgs/PoseStamped on /navsimu/ground_truth/pose for the
evaluation recorder only.
"""

from __future__ import annotations

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from tf2_msgs.msg import TFMessage


class PoseInfoRelay(Node):
    def __init__(self) -> None:
        super().__init__('eval_pose_info_relay')
        self.declare_parameter('robot_frame', 'robot')
        self.declare_parameter('pose_info_topic', '/navsimu/ground_truth/pose_v')
        self.robot_frame = str(self.get_parameter('robot_frame').value).strip('/')
        topic = str(self.get_parameter('pose_info_topic').value)
        self.pub = self.create_publisher(PoseStamped, '/navsimu/ground_truth/pose', 50)
        self.create_subscription(TFMessage, topic, self._on_pose_info, 50)
        self.get_logger().info(
            f'Evaluation pose relay: {topic} -> /navsimu/ground_truth/pose (frame {self.robot_frame})'
        )

    def _on_pose_info(self, msg: TFMessage) -> None:
        for tr in msg.transforms:
            child = tr.child_frame_id.strip('/')
            if child != self.robot_frame and not child.endswith('/' + self.robot_frame):
                continue
            out = PoseStamped()
            out.header.stamp = tr.header.stamp
            out.header.frame_id = tr.header.frame_id.strip('/') or 'world'
            out.pose.position.x = tr.transform.translation.x
            out.pose.position.y = tr.transform.translation.y
            out.pose.position.z = tr.transform.translation.z
            out.pose.orientation = tr.transform.rotation
            self.pub.publish(out)
            return


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = PoseInfoRelay()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

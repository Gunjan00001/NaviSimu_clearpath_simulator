"""Evaluation-only relay: Gazebo pose/info TFMessage -> /navsimu/ground_truth/pose."""

from __future__ import annotations

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from tf2_msgs.msg import TFMessage


class PoseInfoRelay(Node):
    def __init__(self) -> None:
        super().__init__('eval_pose_info_relay')
        self.declare_parameter('world', 'warehouse')
        self.declare_parameter('robot_frame', 'robot')
        self.declare_parameter('pose_info_topic', '')
        world = str(self.get_parameter('world').value)
        self.robot_frame = str(self.get_parameter('robot_frame').value)
        topic = str(self.get_parameter('pose_info_topic').value) or f'/world/{world}/pose/info'
        self.pub = self.create_publisher(PoseStamped, '/navsimu/ground_truth/pose', 50)
        self.create_subscription(TFMessage, topic, self._on_pose_info, 50)
        self.get_logger().info(f'Evaluation pose relay: {topic} -> /navsimu/ground_truth/pose (frame {self.robot_frame})')

    def _on_pose_info(self, msg: TFMessage) -> None:
        for tr in msg.transforms:
            child = tr.child_frame_id
            if child != self.robot_frame and not child.endswith('/' + self.robot_frame):
                continue
            out = PoseStamped()
            out.header.stamp = tr.header.stamp
            out.header.frame_id = tr.header.frame_id or 'world'
            out.pose.position.x = tr.transform.translation.x
            out.pose.position.y = tr.transform.translation.y
            out.pose.position.z = tr.transform.translation.z
            out.pose.orientation = tr.transform.rotation
            self.pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = PoseInfoRelay()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

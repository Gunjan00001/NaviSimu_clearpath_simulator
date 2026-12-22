"""Evaluation-only contact filter: republish only obstacle contacts.

The robot's wheel contact sensors always report the resting contact with the
warehouse ground plane, so the raw bridged Gazebo stream contains continuous
wheel-ground contacts. This node subscribes to the raw bridge output and
republishes only contacts that involve something other than the ground plane on
/navsimu/contacts, so that stream contains real collision events only.
"""

from __future__ import annotations

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from ros_gz_interfaces.msg import Contacts

from .ground_truth_recorder import is_ground_contact


class ContactsFilter(Node):
    def __init__(self) -> None:
        super().__init__('contacts_filter')
        self.declare_parameter('input_topic', '/navsimu/contacts_raw')
        self.declare_parameter('output_topic', '/navsimu/contacts')
        input_topic = str(self.get_parameter('input_topic').value)
        output_topic = str(self.get_parameter('output_topic').value)
        self.pub = self.create_publisher(Contacts, output_topic, 50)
        self.create_subscription(Contacts, input_topic, self._on_contacts, 50)
        self.get_logger().info(f'Contact filter: {input_topic} -> {output_topic} (drops wheel-ground contacts)')

    def _on_contacts(self, msg: Contacts) -> None:
        kept = [
            contact
            for contact in msg.contacts
            if not is_ground_contact(
                getattr(contact.collision1, 'name', ''),
                getattr(contact.collision2, 'name', ''),
            )
        ]
        if not kept:
            return
        out = Contacts()
        out.header = msg.header
        out.contacts = kept
        self.pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = ContactsFilter()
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

#!/usr/bin/env python3
"""Start Nav2's lifecycle-managed nodes only after localization and TF are ready.

Nav2's controller_server activation waits for the map->odom->base_link TF and
its lifecycle_manager blocks on that activation.  If Nav2 is launched together
with the simulator (before cuVSLAM has produced its first pose), activation can
stall the lifecycle bringup.  This gate subscribes to the localization status, waits for both TRACKING and a
valid map->base_link transform, then asks lifecycle_manager_navigation to run
STARTUP.  It does not wait for /map; Nav2's static layer tolerates a map that
arrives later (via transient-local subscription), and activating early keeps
the mission node from racing an inactive NavigateToPose server.
"""

from __future__ import annotations

import rclpy
from nav2_msgs.srv import ManageLifecycleNodes
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener


class Nav2StartupGate(Node):
    def __init__(self) -> None:
        super().__init__('nav2_startup_gate')
        self.declare_parameter('status_topic', '/navsimu/localization/status')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('lifecycle_service', '/lifecycle_manager_navigation/manage_nodes')
        self.declare_parameter('poll_period_s', 0.5)
        p = lambda name: self.get_parameter(name).value  # noqa: E731
        self.loc_status = 'INITIALIZING'
        self.started = False
        self.pending = False
        self._wait_logged = False
        self.create_subscription(String, str(p('status_topic')), self._on_status, 10)
        self.tf_buffer = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.client = self.create_client(ManageLifecycleNodes, str(p('lifecycle_service')))
        self.map_frame = str(p('map_frame'))
        self.base_frame = str(p('base_frame'))
        self.create_timer(float(p('poll_period_s')), self._tick)
        self.get_logger().info(
            f'Nav2 startup gate waiting for status TRACKING and {self.map_frame}->{self.base_frame} TF'
        )

    def _on_status(self, msg: String) -> None:
        self.loc_status = str(msg.data).strip()

    def _tick(self) -> None:
        if self.started or self.pending:
            return
        if self.loc_status != 'TRACKING':
            return
        try:
            self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except TransformException:
            return
        if not self.client.service_is_ready():
            if not self._wait_logged:
                self._wait_logged = True
                self.get_logger().info('Nav2 startup gate: localization/TF ready; waiting for lifecycle service')
            return
        self.pending = True
        req = ManageLifecycleNodes.Request()
        req.command = ManageLifecycleNodes.Request.STARTUP
        fut = self.client.call_async(req)
        fut.add_done_callback(self._on_response)
        self.get_logger().info('Nav2 startup gate: requesting lifecycle_manager_navigation STARTUP')

    def _on_response(self, fut) -> None:
        self.pending = False
        try:
            ok = bool(fut.result().success)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'Nav2 startup gate: STARTUP call failed: {exc}')
            return
        if ok:
            self.started = True
            self.get_logger().info('Nav2 startup gate: lifecycle startup succeeded; Nav2 is active')
        else:
            self.get_logger().warn('Nav2 startup gate: lifecycle manager reported startup failure; retrying')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = Nav2StartupGate()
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

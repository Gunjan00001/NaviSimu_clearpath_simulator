"""Evaluation-only recorder: ground-truth poses and contact events -> CSV files.

This node is the ONLY consumer of /navsimu/ground_truth/pose and
/navsimu/contacts. It is started only when evaluation recording is enabled.
"""

from __future__ import annotations

import csv
import math
import os
import sys

from .metrics import world_to_start_frame


def _yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _stamp_seconds(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def is_ground_contact(collision1_name: str, collision2_name: str) -> bool:
    """True for wheel/body contacts with the simulator's ground plane."""
    return 'ground_plane' in str(collision1_name).lower() or 'ground_plane' in str(collision2_name).lower()


def count_obstacle_contacts(collision_pairs) -> int:
    """Count contacts with the environment, ignoring persistent wheel-ground contacts.

    Wheel contact sensors always report the resting contact with the warehouse
    ground plane; those are not collisions with obstacles and must not fail the
    zero-collisions acceptance gate.
    """
    return sum(1 for name1, name2 in collision_pairs if not is_ground_contact(name1, name2))


class GroundTruthRecorder:
    """CSV writer used by the ROS node (kept separate so file logic is easy to test)."""

    def __init__(self, run_dir: str, spawn_x: float = 0.0, spawn_y: float = 0.0, spawn_yaw: float = 0.0) -> None:
        self.run_dir = run_dir
        self.spawn = (float(spawn_x), float(spawn_y), float(spawn_yaw))
        os.makedirs(run_dir, exist_ok=True)
        # Both files exist with their headers from startup (docs/plan.md Task 7):
        # a header-only collisions.csv means the recorder ran and no contacts
        # message arrived, i.e. zero contacts. A missing file fails the gate.
        self._gt_file = open(os.path.join(run_dir, "ground_truth.csv"), "w", encoding="utf-8", newline="")
        self._gt = csv.writer(self._gt_file)
        self._gt.writerow(["t_sim", "x", "y", "yaw"])
        self._gt_file.flush()
        self._col_file = open(os.path.join(run_dir, "collisions.csv"), "w", encoding="utf-8", newline="")
        self._col = csv.writer(self._col_file)
        self._col.writerow(["t_sim", "n_contacts"])
        self._col_file.flush()

    def record_pose_world(self, t_sim: float, x: float, y: float, yaw: float) -> None:
        sx, sy, syaw = world_to_start_frame(x, y, yaw, *self.spawn)
        self._gt.writerow([f"{float(t_sim):.9f}", f"{sx:.6f}", f"{sy:.6f}", f"{syaw:.6f}"])
        self._gt_file.flush()

    def record_contacts(self, t_sim: float, n_contacts: int) -> None:
        self._col.writerow([f"{float(t_sim):.9f}", int(n_contacts)])
        self._col_file.flush()

    def close(self) -> None:
        for fh in (self._gt_file, self._col_file):
            if fh is None:
                continue
            try:
                fh.close()
            except OSError:
                pass


def main(args: list[str] | None = None) -> int:
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from ros_gz_interfaces.msg import Contacts

    class RecorderNode(Node):
        def __init__(self) -> None:
            super().__init__("ground_truth_recorder")
            self.declare_parameter("run_dir", "")
            self.declare_parameter("spawn_x", 0.0)
            self.declare_parameter("spawn_y", 0.0)
            self.declare_parameter("spawn_yaw", 0.0)
            run_dir = str(self.get_parameter("run_dir").value)
            if not run_dir:
                raise RuntimeError("ground_truth_recorder requires the run_dir parameter")
            os.makedirs(run_dir, exist_ok=True)
            run_dir = os.path.abspath(run_dir)
            self.recorder = GroundTruthRecorder(
                run_dir,
                float(self.get_parameter("spawn_x").value),
                float(self.get_parameter("spawn_y").value),
                float(self.get_parameter("spawn_yaw").value),
            )
            self.create_subscription(PoseStamped, "/navsimu/ground_truth/pose", self._on_pose, 50)
            self.create_subscription(Contacts, "/navsimu/contacts", self._on_contacts, 50)
            self.get_logger().info(f"Recording evaluation ground truth under {run_dir}")

        def _on_pose(self, msg: PoseStamped) -> None:
            p = msg.pose.position
            q = msg.pose.orientation
            self.recorder.record_pose_world(
                _stamp_seconds(msg.header.stamp), p.x, p.y, _yaw_from_quaternion(q.x, q.y, q.z, q.w)
            )

        def _on_contacts(self, msg: Contacts) -> None:
            pairs = [
                (getattr(c.collision1, "name", ""), getattr(c.collision2, "name", ""))
                for c in msg.contacts
            ]
            n_obstacle = count_obstacle_contacts(pairs)
            if n_obstacle > 0:
                self.recorder.record_contacts(_stamp_seconds(msg.header.stamp), n_obstacle)

        def destroy_node(self) -> bool:
            self.recorder.close()
            return super().destroy_node()

    rclpy.init(args=args)
    node = RecorderNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
"""Fallback controller spawner for CPU-starved startup.

Upstream clearpath_control/launch/control.launch.py spawns
joint_state_broadcaster and platform_velocity_controller with
--controller-manager-timeout 60 (wall seconds). On the shared GPU node a
heavily loaded startup can start the spawner long before the Gazebo
controller_manager plugin finishes loading (>60 s), so the spawner exits FATAL
and the robot has no active velocity controller. This helper uses rclpy to wait
up to 60 min for /controller_manager/list_controllers; if the upstream spawner
already activated both controllers it exits quietly, otherwise it runs the
standard controller_manager spawner with a 300 s timeout.
"""

from __future__ import annotations

import subprocess
import sys
import time

REQUIRED = ("joint_state_broadcaster", "platform_velocity_controller")
SERVICE = "/controller_manager/list_controllers"


def missing_controllers(state: dict[str, bool]) -> list[str]:
    """Return required controllers that are not active yet."""
    return [name for name in REQUIRED if not state.get(name, False)]


def fallback_command(controllers: list[str]) -> str:
    """Build a spawner command for only the missing/inactive controllers."""
    return (
        "ros2 run controller_manager spawner --controller-manager-timeout 300 "
        + " ".join(controllers)
    )


def main() -> int:
    try:
        import rclpy
        from controller_manager_msgs.srv import ListControllers
    except Exception as exc:  # noqa: BLE001
        print(f"ensure_controllers: cannot import ROS interfaces: {exc}", flush=True)
        return 1

    rclpy.init(args=None)
    node = rclpy.create_node("ensure_controllers")
    client = node.create_client(ListControllers, SERVICE)
    try:
        deadline = time.monotonic() + 3600.0
        service_seen = False
        waited_after_ready = False
        while time.monotonic() < deadline:
            if not client.service_is_ready():
                rclpy.spin_once(node, timeout_sec=0.5)
                continue
            if not service_seen:
                service_seen = True
                print("ensure_controllers: controller_manager service is ready", flush=True)
            req = ListControllers.Request()
            fut = client.call_async(req)
            t_end = time.monotonic() + 10.0
            while time.monotonic() < t_end and not fut.done():
                rclpy.spin_once(node, timeout_sec=0.1)
            state = {}
            if fut.done() and fut.result() is not None:
                for c in fut.result().controller:
                    if c.name in REQUIRED:
                        state[c.name] = (c.state == "active")
            missing = missing_controllers(state)
            if not missing:
                return 0
            if not waited_after_ready:
                # Let the upstream 60 s spawner (which may have started waiting
                # before this helper) finish the normal load/activate sequence.
                waited_after_ready = True
                t_wait = time.monotonic() + 15.0
                while time.monotonic() < t_wait:
                    rclpy.spin_once(node, timeout_sec=0.2)
                continue
            print(
                "ensure_controllers: controllers not active after startup; "
                f"running fallback spawner (state={state}, missing={missing})",
                flush=True,
            )
            # Spawn only controllers that are not active: passing an already
            # active controller to the Jazzy spawner fails configure and aborts
            # the whole invocation before it reaches the missing controller
            # (TEST-0057 seed 22).
            r = subprocess.run(
                fallback_command(missing),
                shell=True,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                timeout=360,
            )
            if r.stdout:
                print(r.stdout, flush=True)
            if r.returncode == 0:
                return 0
            print(f"ensure_controllers: fallback spawner failed rc={r.returncode}", flush=True)
            time.sleep(5.0)
        print(
            f"ensure_controllers: gave up waiting for active controllers (service_seen={service_seen})",
            flush=True,
        )
        return 1
    finally:
        try:
            node.destroy_node()
            rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass


if __name__ == "__main__":
    sys.exit(main())

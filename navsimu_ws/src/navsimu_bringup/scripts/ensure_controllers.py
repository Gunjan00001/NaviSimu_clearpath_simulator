#!/usr/bin/env python3
"""Fallback controller spawner for CPU-starved startup.

Upstream clearpath_control/launch/control.launch.py spawns
joint_state_broadcaster and platform_velocity_controller with
--controller-manager-timeout 60. On the shared GPU node a heavily loaded
startup can delay the Gazebo controller_manager plugin past 60 s wall while the
spawner process itself starts immediately; spawner then exits FATAL and the
robot has no active velocity controller. This helper waits up to 15 min for the
controller_manager service; if the upstream spawner already activated both
controllers it does nothing, otherwise it runs the standard controller_manager
spawner again with a generous timeout.
"""

from __future__ import annotations

import re
import subprocess
import sys
import time

REQUIRED = ("joint_state_broadcaster", "platform_velocity_controller")


def run(cmd: str, timeout: float = 20.0) -> subprocess.CompletedProcess:
    try:
        return subprocess.run(
            cmd, shell=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, timeout=timeout,
        )
    except subprocess.TimeoutExpired as exc:
        out = exc.output.decode() if isinstance(exc.output, bytes) else (exc.output or "")
        return subprocess.CompletedProcess(cmd, 124, out, "")


def active_controllers() -> dict[str, bool] | None:
    r = run("ros2 control list_controllers", timeout=20.0)
    if r.returncode != 0:
        return None
    state: dict[str, bool] = {}
    for line in r.stdout.splitlines():
        p = line.split()
        if p and p[0] in REQUIRED and len(p) >= 3:
            state[p[0]] = p[-1] == "active"
    return state


def main() -> int:
    deadline = time.monotonic() + 900.0
    saw_manager = False
    while time.monotonic() < deadline:
        state = active_controllers()
        if state is not None:
            saw_manager = True
            if all(state.get(name, False) for name in REQUIRED):
                return 0
            # Give the upstream 60 s spawner (which may have started waiting
            # before this helper) a chance to finish the normal activation.
            time.sleep(10.0)
            state = active_controllers()
            if state is not None and all(state.get(name, False) for name in REQUIRED):
                return 0
            print(
                "ensure_controllers: controllers not active after startup; "
                f"running fallback spawner (state={state})",
                flush=True,
            )
            r = run(
                "ros2 run controller_manager spawner --controller-manager-timeout 300 "
                + " ".join(REQUIRED),
                timeout=360.0,
            )
            if r.stdout:
                print(r.stdout, flush=True)
            if r.returncode == 0:
                return 0
            print(f"ensure_controllers: fallback spawner failed rc={r.returncode}", flush=True)
            # Retry once after a short pause (e.g. transient service race).
            time.sleep(5.0)
        time.sleep(2.0)
    print(
        "ensure_controllers: controller_manager service did not become ready "
        f"(saw_manager={saw_manager})",
        flush=True,
    )
    return 1


if __name__ == "__main__":
    sys.exit(main())

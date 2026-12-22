#!/usr/bin/env python3
"""Check that the running simulation publishes the canonical NaviSimu topics."""

from __future__ import annotations

import argparse
import math
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, LaserScan


class ContractChecker(Node):
    def __init__(self) -> None:
        super().__init__('navsimu_contract_checker')
        # Reliable QoS matches the canonical bridges. Best-effort subscriptions
        # silently dropped ~1 MB RGB/depth frames on the 1-CPU GPU-node chroot
        # (CycloneDDS/FastDDS), while all small topics arrived.
        qos = QoSProfile(depth=10, reliability=QoSReliabilityPolicy.RELIABLE)
        self.latest = {}
        self.clock_first = None
        self.clock_last = None
        self.create_subscription(Clock, '/clock', self._on_clock, qos)
        self.create_subscription(Image, '/navsimu/camera/rgb', lambda m: self._set('rgb', m), qos)
        self.create_subscription(Image, '/navsimu/camera/depth', lambda m: self._set('depth', m), qos)
        self.create_subscription(CameraInfo, '/navsimu/camera/info', lambda m: self._set('info', m), qos)
        self.create_subscription(Imu, '/navsimu/imu', lambda m: self._set('imu', m), qos)
        self.create_subscription(LaserScan, '/navsimu/scan', lambda m: self._set('scan', m), qos)
        self.create_subscription(Odometry, '/navsimu/wheel_odom', lambda m: self._set('wheel_odom', m), qos)

    def _set(self, name: str, msg) -> None:
        self.latest[name] = msg

    def _on_clock(self, msg: Clock) -> None:
        t = msg.clock.sec + msg.clock.nanosec * 1e-9
        if self.clock_first is None:
            self.clock_first = t
        self.clock_last = t


def _finite(*values: float) -> bool:
    return all(math.isfinite(v) for v in values)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--timeout', type=float, default=60.0, help='seconds to wait for all checks')
    args, ros_args = parser.parse_known_args(argv)

    rclpy.init(args=ros_args)
    node = ContractChecker()
    deadline = time.monotonic() + args.timeout
    try:
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            ready = set(node.latest) == {'rgb', 'depth', 'info', 'imu', 'scan', 'wheel_odom'}
            clock_ok = (
                node.clock_first is not None
                and node.clock_last is not None
                and node.clock_last - node.clock_first >= 0.5
            )
            if ready and clock_ok:
                break
    finally:
        rclpy.shutdown()

    results: list[tuple[str, bool, str]] = []
    lat = node.latest
    clock_ok = node.clock_first is not None and node.clock_last is not None and node.clock_last - node.clock_first >= 0.5
    results.append(('clock', clock_ok, f'advanced {0.0 if node.clock_first is None else node.clock_last - node.clock_first:.2f} s'))

    rgb = lat.get('rgb')
    results.append(('rgb', rgb is not None and rgb.encoding == 'rgb8', f'encoding={None if rgb is None else rgb.encoding}'))
    depth = lat.get('depth')
    results.append(('depth', depth is not None and depth.encoding == '32FC1', f'encoding={None if depth is None else depth.encoding}'))
    info = lat.get('info')
    results.append(('camera_info', info is not None and info.k[0] > 0.0, f'fx={None if info is None else info.k[0]}'))
    imu = lat.get('imu')
    imu_ok = False
    if imu is not None:
        g = imu.angular_velocity
        a = imu.linear_acceleration
        imu_ok = _finite(g.x, g.y, g.z, a.x, a.y, a.z)
    results.append(('imu', imu_ok, 'finite angular velocity/acceleration' if imu_ok else 'missing or non-finite'))
    scan = lat.get('scan')
    scan_ok = False
    scan_detail = 'missing'
    if scan is not None:
        span_deg = math.degrees(scan.angle_max - scan.angle_min)
        scan_ok = span_deg >= 350.0 and math.isfinite(scan.range_max) and scan.range_max >= 5.0
        scan_detail = f'span={span_deg:.1f} deg range_max={scan.range_max:.2f}'
    results.append(('scan', scan_ok, scan_detail))
    results.append(('wheel_odom', lat.get('wheel_odom') is not None, 'present' if lat.get('wheel_odom') is not None else 'missing'))

    ok = True
    for name, passed, detail in results:
        print(f'{"PASS" if passed else "FAIL"} {name}: {detail}')
        ok = ok and passed
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())

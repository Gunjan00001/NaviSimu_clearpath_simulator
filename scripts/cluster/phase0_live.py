#!/usr/bin/env python3
"""Live Phase 0 gate on the GPU node: sim + localization adapter + teleop loop."""

from __future__ import annotations

import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Monitor(Node):
    def __init__(self):
        super().__init__('phase0_live_monitor')
        self.clock_s = 0.0
        self.statuses = []
        self.status = 'INITIALIZING'
        self.poses = []
        self.pose = None
        self.tf_ok = 0
        self.tf_fail = 0
        self.last_tf = None
        self.create_subscription(Clock, '/clock', self.on_clock, 100)
        self.create_subscription(String, '/navsimu/localization/status', self.on_status, 100)
        self.create_subscription(PoseStamped, '/navsimu/localization/slam_pose', self.on_pose, 100)
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.tf_buffer = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def on_clock(self, msg):
        self.clock_s = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9

    def on_status(self, msg):
        self.status = str(msg.data).strip()
        self.statuses.append((self.clock_s, self.status))

    def on_pose(self, msg):
        p = msg.pose.position
        q = msg.pose.orientation
        t = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        y = yaw_of(q)
        self.pose = (t, float(p.x), float(p.y), y)
        self.poses.append(self.pose)
        try:
            tr = self.tf_buffer.lookup_transform('map', 'base_link', Time())
            self.tf_ok += 1
            self.last_tf = (
                round(tr.transform.translation.x, 4),
                round(tr.transform.translation.y, 4),
                round(tr.transform.translation.z, 4),
            )
        except TransformException:
            self.tf_fail += 1

    def send(self, lin=0.0, ang=0.0):
        m = TwistStamped()
        sec = int(self.clock_s)
        nsec = int(max(0.0, (self.clock_s - sec) * 1e9))
        m.header.stamp.sec = sec
        m.header.stamp.nanosec = nsec
        m.header.frame_id = 'base_link'
        m.twist.linear.x = float(lin)
        m.twist.angular.z = float(ang)
        self.cmd_pub.publish(m)


def kill_group(proc, sig, wait_s=8.0):
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(proc.pid, sig)
    except ProcessLookupError:
        return
    try:
        proc.wait(timeout=wait_s)
    except subprocess.TimeoutExpired:
        pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out-dir', required=True)
    ap.add_argument('--seed', type=int, default=11)
    ap.add_argument('--startup-timeout', type=float, default=360.0)
    ap.add_argument('--loc-timeout', type=float, default=240.0)
    ap.add_argument('--drive-timeout', type=float, default=300.0)
    args = ap.parse_args()
    out_dir = os.path.abspath(args.out_dir)
    os.makedirs(out_dir, exist_ok=True)
    env = os.environ.copy()
    env['PYTHONUNBUFFERED'] = '1'

    sim_log = open(os.path.join(out_dir, 'sim.log'), 'w', encoding='utf-8')
    adapt_log = open(os.path.join(out_dir, 'adapter.log'), 'w', encoding='utf-8')
    rclpy.init()
    node = Monitor()

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)

    sim = subprocess.Popen(
        ['ros2', 'launch', 'navsimu_bringup', 'sim.launch.py', 'headless:=true', f'seed:={args.seed}'],
        stdout=sim_log, stderr=subprocess.STDOUT, env=env, start_new_session=True,
    )
    t0 = time.monotonic()
    ready = False
    while time.monotonic() - t0 < args.startup_timeout:
        rclpy.spin_once(node, timeout_sec=0.1)
        if sim.poll() is not None:
            break
        try:
            with open(os.path.join(out_dir, 'sim.log'), 'r', encoding='utf-8', errors='ignore') as fh:
                if 'Configured and activated platform_velocity_controller' in fh.read():
                    ready = True
                    break
        except OSError:
            pass
    print(f'sim_ready={ready} elapsed={time.monotonic() - t0:.1f}s', flush=True)

    loc = None
    if ready:
        loc = subprocess.Popen(
            ['ros2', 'launch', 'navsimu_bringup', 'localization.launch.py', f'map_save_dir:={out_dir}'],
            stdout=adapt_log, stderr=subprocess.STDOUT, env=env, start_new_session=True,
        )
        t1 = time.monotonic()
        while time.monotonic() - t1 < args.loc_timeout:
            rclpy.spin_once(node, timeout_sec=0.05)
            if node.status == 'TRACKING' and node.pose is not None:
                break
        print(f'localization_ready={node.status == "TRACKING"} status={node.status} '
              f'poses={len(node.poses)} elapsed={time.monotonic() - t1:.1f}s', flush=True)

    drive_ok = False
    if node.status == 'TRACKING' and node.pose is not None:
        start_pose = node.pose
        t_start = time.monotonic()
        phase = 'forward1'
        phase_t0 = node.clock_s
        yaw_acc = 0.0
        prev_yaw = node.pose[3]
        last_cmd = 0.0
        last_log = 0.0
        while time.monotonic() - t_start < args.drive_timeout:
            rclpy.spin_once(node, timeout_sec=0.02)
            now_wall = time.monotonic()
            now_s = node.clock_s
            if node.pose is not None and phase == 'rotate':
                yaw_acc += wrap(node.pose[3] - prev_yaw)
                prev_yaw = node.pose[3]
            if now_wall - last_cmd >= 0.05:
                last_cmd = now_wall
                if phase == 'forward1':
                    if now_s - phase_t0 < 3.0:
                        node.send(0.45, 0.0)
                    else:
                        node.send(0.0, 0.0)
                        phase, phase_t0 = 'pause1', now_s
                elif phase == 'pause1':
                    node.send(0.0, 0.0)
                    if now_s - phase_t0 >= 0.5:
                        phase, phase_t0 = 'rotate', now_s
                        prev_yaw = node.pose[3] if node.pose else prev_yaw
                elif phase == 'rotate':
                    if abs(yaw_acc) < 2.9 and now_s - phase_t0 < 8.0:
                        node.send(0.0, 0.65)
                    else:
                        node.send(0.0, 0.0)
                        phase, phase_t0 = 'pause2', now_s
                elif phase == 'pause2':
                    node.send(0.0, 0.0)
                    if now_s - phase_t0 >= 0.5:
                        phase, phase_t0 = 'forward2', now_s
                elif phase == 'forward2':
                    if now_s - phase_t0 < 3.0:
                        node.send(0.45, 0.0)
                    else:
                        node.send(0.0, 0.0)
                        phase, phase_t0 = 'stop', now_s
                        drive_ok = True
                elif phase == 'stop':
                    node.send(0.0, 0.0)
                    if now_s - phase_t0 >= 0.8:
                        break
            if now_wall - last_log >= 5.0:
                last_log = now_wall
                print(f'drive phase={phase} sim_t={node.clock_s:.2f} yaw_acc={yaw_acc:.2f} '
                      f'pose={node.pose}', flush=True)
        for _ in range(10):
            node.send(0.0, 0.0)
            spin(0.05)

    save_result = {'called': False, 'success': None, 'message': ''}
    if node.status == 'TRACKING':
        client = node.create_client(Trigger, '/navsimu/localization/save_map')
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline and not client.service_is_ready():
            rclpy.spin_once(node, timeout_sec=0.05)
        if client.service_is_ready():
            save_result['called'] = True
            fut = client.call_async(Trigger.Request())
            deadline = time.monotonic() + 40.0
            while time.monotonic() < deadline and not fut.done():
                rclpy.spin_once(node, timeout_sec=0.05)
            if fut.done() and fut.result() is not None:
                res = fut.result()
                save_result['success'] = bool(res.success)
                save_result['message'] = str(res.message)
            else:
                save_result['message'] = 'timed out waiting for save_map response'
        else:
            save_result['message'] = 'save_map service not available'
    print('SAVE_MAP', json.dumps(save_result), flush=True)

    # Shutdown launches
    for sig in (signal.SIGINT,):
        kill_group(loc, sig, 6.0)
    kill_group(loc, signal.SIGTERM, 4.0)
    kill_group(loc, signal.SIGKILL, 3.0)
    spin(0.5)
    adapt_log.close()
    kill_group(sim, signal.SIGINT, 8.0)
    kill_group(sim, signal.SIGTERM, 4.0)
    kill_group(sim, signal.SIGKILL, 3.0)
    sim_log.close()

    statuses = node.statuses
    first = next((i for i, (_, s) in enumerate(statuses) if s == 'TRACKING'), None)
    after = statuses[first:] if first is not None else []
    counts_after = {}
    for _, s in after:
        counts_after[s] = counts_after.get(s, 0) + 1
    frac = counts_after.get('TRACKING', 0) / len(after) if after else 0.0
    status_counts = {}
    for _, s in statuses:
        status_counts[s] = status_counts.get(s, 0) + 1
    start_pose = node.poses[0] if node.poses else None
    end_pose = node.poses[-1] if node.poses else None
    displacement = None
    max_from_start = None
    path_length = None
    if start_pose and end_pose:
        displacement = round(math.hypot(end_pose[1] - start_pose[1], end_pose[2] - start_pose[2]), 3)
        max_from_start = round(max(math.hypot(p[1] - start_pose[1], p[2] - start_pose[2]) for p in node.poses), 3)
        path_length = round(sum(
            math.hypot(node.poses[i][1] - node.poses[i - 1][1], node.poses[i][2] - node.poses[i - 1][2])
            for i in range(1, len(node.poses))
        ), 3)
    map_files = []
    map_dir = os.path.join(out_dir, 'cuvslam_map')
    for root, _, files in os.walk(map_dir):
        for name in files:
            fp = os.path.join(root, name)
            map_files.append((os.path.relpath(fp, out_dir), os.path.getsize(fp)))
    stats = {
        'sim_ready': ready,
        'drive_ok': drive_ok,
        'n_status': len(statuses),
        'status_counts': status_counts,
        'first_tracking_index': first,
        'n_status_after_first_tracking': len(after),
        'status_counts_after_first_tracking': counts_after,
        'fraction_tracking_after_first_tracking': round(frac, 4),
        'n_poses': len(node.poses),
        'first_pose': None if start_pose is None else [round(v, 4) for v in start_pose],
        'last_pose': None if end_pose is None else [round(v, 4) for v in end_pose],
        'displacement_m': displacement,
        'max_distance_from_start_m': max_from_start,
        'path_length_m': path_length,
        'tf_ok_samples': node.tf_ok,
        'tf_fail_samples': node.tf_fail,
        'last_tf_map_base_link': node.last_tf,
        'save_map': save_result,
        'map_files': map_files,
    }
    with open(os.path.join(out_dir, 'stats.json'), 'w', encoding='utf-8') as fh:
        json.dump(stats, fh, indent=2, sort_keys=True)
    print('PHASE0_LIVE_STATS ' + json.dumps(stats, sort_keys=True), flush=True)
    for name in ('adapter.log', 'sim.log'):
        path = os.path.join(out_dir, name)
        try:
            with open(path, 'r', encoding='utf-8', errors='replace') as fh:
                lines = fh.readlines()
            print(f'--- {name} tail ---')
            print(''.join(lines[-12:]))
        except OSError:
            pass
    ok = (
        ready
        and drive_ok
        and first is not None
        and frac >= 0.90
        and len(node.poses) > 50
        and max_from_start is not None
        and max_from_start >= 0.8
        and path_length is not None
        and path_length >= 2.0
        and node.tf_ok > 0
        and save_result.get('success') is True
        and len(map_files) > 0
    )
    print('PHASE0_LIVE_OK' if ok else 'PHASE0_LIVE_NOT_OK', flush=True)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())

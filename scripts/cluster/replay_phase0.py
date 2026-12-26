#!/usr/bin/env python3
"""Replay a recorded sensor bag through the real cuVSLAM adapter node (GPU)."""

from __future__ import annotations

import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException, TransformListener

from navsimu_eval.replay import (
    error_timeseries,
    map_odom_timeseries,
    merged_static_transforms,
    parse_adapter_jump_summary,
    terminate_process_group,
)


def yaw_from_q(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class Monitor(Node):
    def __init__(self):
        super().__init__('phase0_replay_monitor')
        self.clock_s = None
        self.statuses = []
        self.poses = []
        self.gt = []
        self.vo_poses = []
        self.create_subscription(Clock, '/clock', self.on_clock, 100)
        self.create_subscription(String, '/navsimu/localization/status', self.on_status, 100)
        self.create_subscription(PoseStamped, '/navsimu/localization/slam_pose', self.on_pose, 100)
        self.create_subscription(PoseStamped, '/navsimu/localization/vo_pose', self.on_vo, 100)
        self.create_subscription(PoseStamped, '/navsimu/ground_truth/pose', self.on_gt, 100)
        self.tf_buffer = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf_buffer, self)
        static_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.tf_static_pub = self.create_publisher(TFMessage, '/tf_static', static_qos)
        self.tf_static_msgs = []

    def on_clock(self, msg):
        self.clock_s = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9

    def on_status(self, msg):
        self.statuses.append((self.clock_s, str(msg.data)))

    def on_pose(self, msg):
        t = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        p = msg.pose.position
        q = msg.pose.orientation
        self.poses.append((t, p.x, p.y, p.z, yaw_from_q(q.x, q.y, q.z, q.w)))

    def on_vo(self, msg):
        t = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        p = msg.pose.position
        q = msg.pose.orientation
        self.vo_poses.append((t, p.x, p.y, p.z, yaw_from_q(q.x, q.y, q.z, q.w)))

    def on_gt(self, msg):
        t = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        p = msg.pose.position
        q = msg.pose.orientation
        self.gt.append((t, p.x, p.y, p.z, yaw_from_q(q.x, q.y, q.z, q.w)))


def spin_for(node, seconds, keep=None):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
        if keep is not None and keep():
            break


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bag', required=True)
    ap.add_argument('--out-dir', required=True)
    ap.add_argument('--rate', type=float, default=1.0)
    ap.add_argument('--timeout', type=float, default=240.0)
    ap.add_argument('--adapter-param', action='append', default=[],
                    help='Adapter ROS parameter override KEY:=VALUE (repeatable)')
    ap.add_argument('--skip-save-map', action='store_true',
                    help='Diagnostic runs: do not call the save_map service')
    ap.add_argument('--start-offset', type=float, default=None,
                    help='Bag-time offset (s) to start playback at')
    ap.add_argument('--playback-duration', type=float, default=None,
                    help='Bag-time duration (s) to play, when testing a segment')
    args = ap.parse_args()
    adapter_params = []
    for item in args.adapter_param:
        if ':=' not in item or not item.split(':=', 1)[0]:
            ap.error(f'--adapter-param expects KEY:=VALUE, got {item!r}')
        adapter_params.append(item)

    out_dir = os.path.abspath(args.out_dir)
    os.makedirs(out_dir, exist_ok=True)
    bag_log = open(os.path.join(out_dir, 'bag_play.log'), 'w', encoding='utf-8')
    adapter_log_path = os.path.join(out_dir, 'adapter.log')
    adapter_log = open(adapter_log_path, 'w', encoding='utf-8')

    env = os.environ.copy()
    env.setdefault('HOME', '/tmp')
    env['PYTHONUNBUFFERED'] = '1'

    rclpy.init()
    node = Monitor()

    adapter_cmd = [
        'ros2', 'run', 'navsimu_explorer', 'cuvslam_adapter',
        '--ros-args', '-r', '__node:=cuvslam_adapter',
        '-p', 'use_sim_time:=true',
        '-p', f'map_save_dir:={out_dir}',
    ]
    for override in adapter_params:
        adapter_cmd.extend(['-p', override])
    adapter = subprocess.Popen(
        adapter_cmd, stdout=adapter_log, stderr=subprocess.STDOUT, env=env,
        start_new_session=True,
    )
    # The rosbag2 player can publish the one-shot /tf_static samples before
    # DDS discovery completes with the adapter. Republish the recorded static
    # transforms from a transient-local publisher so late readers get them
    # (equivalent to robot_state_publisher's latched /tf_static in a live run).
    import rosbag2_py
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=args.bag, storage_id='mcap'),
        rosbag2_py.ConverterOptions('cdr', 'cdr'),
    )
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/tf_static']))
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == '/tf_static':
            node.tf_static_msgs.append(deserialize_message(data, TFMessage))
    print(f'loaded {len(node.tf_static_msgs)} static TF messages from bag', flush=True)
    spin_for(node, 2.5)
    # Merge all recorded /tf_static messages into one transient-local latched
    # sample so late-joining adapter nodes receive every static transform even
    # on a depth-1 durable writer (publishing 3 messages only latches the last).
    merged_static = TFMessage()
    merged_static.transforms.extend(merged_static_transforms(node.tf_static_msgs))
    if merged_static.transforms:
        node.tf_static_pub.publish(merged_static)
    spin_for(node, 0.3)
    play_cmd = ['ros2', 'bag', 'play', args.bag, '--rate', str(args.rate),
                '--exclude-topics', '/cmd_vel']
    if args.start_offset is not None:
        play_cmd += ['--start-offset', str(args.start_offset)]
    if args.playback_duration is not None:
        play_cmd += ['--playback-duration', str(args.playback_duration)]
    print('PLAY_CMD ' + ' '.join(play_cmd), flush=True)
    bag = subprocess.Popen(
        play_cmd, stdout=bag_log, stderr=subprocess.STDOUT, env=env,
        start_new_session=True,
    )

    t0 = time.monotonic()
    bag_done_at = None
    while time.monotonic() - t0 < args.timeout:
        rclpy.spin_once(node, timeout_sec=0.05)
        if bag.poll() is not None:
            if bag_done_at is None:
                bag_done_at = time.monotonic()
            elif time.monotonic() - bag_done_at > 4.0:
                break
    bag_rc = bag.poll()
    if bag_rc is None:
        terminate_process_group(bag, signal.SIGTERM, wait_s=3.0)
        bag_rc = -999
    spin_for(node, 1.0)

    # Save map service call (skipped for diagnostic matrix runs)
    save_result = {'called': False, 'success': None, 'message': ''}
    if args.skip_save_map:
        save_result['message'] = 'skipped (--skip-save-map)'
        client = None
    else:
        client = node.create_client(Trigger, '/navsimu/localization/save_map')
    deadline = time.monotonic() + 8.0 if client is not None else 0.0
    while client is not None and time.monotonic() < deadline and not client.service_is_ready():
        rclpy.spin_once(node, timeout_sec=0.05)
    if client is None:
        pass
    elif client.service_is_ready():
        save_result['called'] = True
        fut = client.call_async(Trigger.Request())
        deadline = time.monotonic() + 25.0
        while time.monotonic() < deadline and not fut.done():
            rclpy.spin_once(node, timeout_sec=0.05)
        if fut.done() and fut.result() is not None:
            res = fut.result()
            save_result['success'] = bool(res.success)
            save_result['message'] = str(res.message)
        else:
            save_result['message'] = 'save_map call timed out waiting for response'
    else:
        save_result['message'] = 'save_map service not available'
    print('SAVE_MAP', json.dumps(save_result), flush=True)

    # TF checks (latest available)
    tf_info = {}
    for parent, child in (('map', 'base_link'), ('odom', 'base_link'), ('map', 'odom'),
                          ('base_link', 'camera_0_color_optical_frame'), ('base_link', 'imu_0_link')):
        try:
            tr = node.tf_buffer.lookup_transform(parent, child, Time())
            tf_info[f'{parent}->{child}'] = {
                'x': round(tr.transform.translation.x, 4),
                'y': round(tr.transform.translation.y, 4),
                'z': round(tr.transform.translation.z, 4),
            }
        except TransformException as exc:
            tf_info[f'{parent}->{child}'] = f'FAILED: {exc}'
    print('TF', json.dumps(tf_info), flush=True)

    # Terminate adapter
    spin_for(node, 0.5)
    # Kill the whole session/group: ros2 run spawns the adapter node as a
    # child, and signalling only the CLI leaves orphaned adapters on the GPU.
    terminate_process_group(adapter, signal.SIGINT, wait_s=6.0)
    adapter_log.close()
    bag_log.close()
    adapter_rc = adapter.returncode

    # Stats
    statuses = node.statuses
    first_track = next((i for i, (_, s) in enumerate(statuses) if s == 'TRACKING'), None)
    status_counts = {}
    for _, s in statuses:
        status_counts[s] = status_counts.get(s, 0) + 1
    after = statuses[first_track:] if first_track is not None else []
    after_counts = {}
    for _, s in after:
        after_counts[s] = after_counts.get(s, 0) + 1
    frac_tracking_after = (after_counts.get('TRACKING', 0) / len(after)) if after else 0.0

    poses = np.asarray(node.poses, dtype=np.float64) if node.poses else np.zeros((0, 5))
    gts = np.asarray(node.gt, dtype=np.float64) if node.gt else np.zeros((0, 5))
    ate = None
    final_err = None
    max_err = None
    yaw_final_err = None
    first_pose = None
    last_pose = None
    ts_frame = error_timeseries(poses, gts)
    ts_path = os.path.join(out_dir, 'error_timeseries.csv')
    with open(ts_path, 'w', encoding='utf-8', newline='') as fh:
        fh.write('t_sim,est_x,est_y,gt_x,gt_y,error_m,yaw_error_rad\n')
        for row in ts_frame:
            fh.write(','.join(f'{float(v):.6f}' for v in row) + '\n')
    if len(ts_frame):
        err = ts_frame[:, 5]
        ate = float(np.sqrt(np.mean(err ** 2)))
        final_err = float(err[-1])
        max_err = float(np.max(err))
        yaw_final_err = float(ts_frame[-1, 6])
    if len(poses):
        first_pose = [round(float(v), 4) for v in poses[0]]
        last_pose = [round(float(v), 4) for v in poses[-1]]

    with open(adapter_log_path, 'r', encoding='utf-8', errors='replace') as fh:
        adapter_text = fh.read()
    adapter_diag = parse_adapter_jump_summary(adapter_text)

    vo_arr = np.asarray(node.vo_poses, dtype=np.float64) if node.vo_poses else np.zeros((0, 5))
    corr_frame = map_odom_timeseries(poses, vo_arr)
    corr_path = os.path.join(out_dir, 'map_odom_timeseries.csv')
    with open(corr_path, 'w', encoding='utf-8', newline='') as fh:
        fh.write('t_sim,corr_x,corr_y,corr_yaw,step_xy,step_yaw\n')
        for row in corr_frame:
            fh.write(','.join(f'{float(v):.6f}' for v in row) + '\n')
    max_step_xy = float(np.max(corr_frame[:, 4])) if len(corr_frame) else None
    max_step_yaw = float(np.max(corr_frame[:, 5])) if len(corr_frame) else None

    map_dir = os.path.join(out_dir, 'cuvslam_map')
    map_files = []
    for root, _, files in os.walk(map_dir):
        for name in files:
            fp = os.path.join(root, name)
            map_files.append((os.path.relpath(fp, out_dir), os.path.getsize(fp)))

    stats = {
        'bag_rc': bag_rc,
        'play_cmd': play_cmd,
        'wall_elapsed_s': round(time.monotonic() - t0, 2),
        'adapter_rc': adapter_rc,
        'n_status': len(statuses),
        'status_counts': status_counts,
        'first_tracking_index': first_track,
        'n_status_after_first_tracking': len(after),
        'status_counts_after_first_tracking': after_counts,
        'fraction_tracking_after_first_tracking': round(frac_tracking_after, 4),
        'n_poses': int(len(poses)),
        'n_gt': int(len(gts)),
        'adapter_params': list(adapter_params),
        'adapter_vo_jumps': adapter_diag['vo_jumps'],
        'adapter_map_jumps': adapter_diag['map_jumps'],
        'adapter_max_vo_speed': adapter_diag['max_vo_speed'],
        'adapter_max_map_speed': adapter_diag['max_map_speed'],
        'adapter_pose_jump_warnings': adapter_diag['pose_jump_warnings'],
        'adapter_raw_map_jumps': adapter_diag['raw_map_jumps'],
        'adapter_raw_max_map_speed': adapter_diag['raw_max_map_speed'],
        'adapter_raw_map_jump_warnings': adapter_diag['raw_map_jump_warnings'],
        'adapter_wheel_rx': adapter_diag['wheel_rx'],
        'adapter_wheel_invalid': adapter_diag['wheel_invalid'],
        'adapter_wheel_late': adapter_diag['wheel_late'],
        'pose_graph_nodes': adapter_diag['pose_graph_nodes'],
        'pose_graph_accepted_slam': adapter_diag['pose_graph_accepted_slam'],
        'pose_graph_rejected_slam': adapter_diag['pose_graph_rejected_slam'],
        'pose_graph_pending_xy': adapter_diag['pose_graph_pending_xy'],
        'pose_graph_pending_yaw': adapter_diag['pose_graph_pending_yaw'],
        'pose_graph_opt_ms': adapter_diag['pose_graph_opt_ms'],
        'pose_graph_iters': adapter_diag['pose_graph_iters'],
        'pose_graph_cost': adapter_diag['pose_graph_cost'],
        'pose_graph_residual': adapter_diag['pose_graph_residual'],
        'pose_graph_untrusted': adapter_diag['pose_graph_untrusted'],
        'slam_observations_accepted_logged': adapter_diag['slam_observations_accepted_logged'],
        'slam_observations_rejected_logged': adapter_diag['slam_observations_rejected_logged'],
        'slam_gate_xy_rejected_logged': adapter_diag['slam_gate_xy_rejected_logged'],
        'slam_gate_yaw_rejected_logged': adapter_diag['slam_gate_yaw_rejected_logged'],
        'slam_pending_limit_rejected_logged': adapter_diag['slam_pending_limit_rejected_logged'],
        'slam_pending_timeout_rejected_logged': adapter_diag['slam_pending_timeout_rejected_logged'],
        'map_odom_timeseries': corr_path,
        'max_map_odom_step_xy_m': None if max_step_xy is None else round(max_step_xy, 6),
        'max_map_odom_step_yaw_rad': None if max_step_yaw is None else round(max_step_yaw, 6),
        'error_timeseries': ts_path,
        'first_pose': first_pose,
        'last_pose': last_pose,
        'ate_rmse_m_raw': None if ate is None else round(ate, 4),
        'final_xy_error_m': None if final_err is None else round(final_err, 4),
        'max_xy_error_m': None if max_err is None else round(max_err, 4),
        'yaw_final_error_rad': None if yaw_final_err is None else round(yaw_final_err, 4),
        'save_map': save_result,
        'tf': tf_info,
        'map_files': map_files,
        'clock_first_sim': node.clock_s,
    }
    import re as _re
    _pairs = _re.findall(r'pairs=(\d+) rgb_rx=(\d+) depth_rx=(\d+) rgb_drop=(\d+) depth_drop=(\d+)', adapter_text)
    if _pairs:
        stats['adapter_pairs_reported'] = int(_pairs[-1][0])
        stats['adapter_rgb_rx'] = int(_pairs[-1][1])
        stats['adapter_rgb_drop'] = int(_pairs[-1][3])
    print('REPLAY_STATS ' + json.dumps(stats, sort_keys=True), flush=True)
    with open(os.path.join(out_dir, 'stats.json'), 'w', encoding='utf-8') as fh:
        json.dump(stats, fh, indent=2, sort_keys=True)
    print('--- adapter.log tail ---')
    with open(adapter_log_path, 'r', encoding='utf-8', errors='replace') as fh:
        lines = fh.readlines()
    print(''.join(lines[-25:]))
    node.destroy_node()
    rclpy.shutdown()
    ok = (
        bag_rc == 0
        and first_track is not None
        and frac_tracking_after >= 0.90
        and len(poses) > 10
        and (args.skip_save_map or save_result.get('success') is True)
        and (args.skip_save_map or len(map_files) > 0)
        and isinstance(tf_info.get('map->base_link'), dict)
    )
    print('REPLAY_OK' if ok else 'REPLAY_NOT_OK', flush=True)
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())

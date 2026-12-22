#!/usr/bin/env python3
"""Append the NaviSimu sensor overlay to a generated Clearpath robot.urdf.xacro.

Clearpath generates ``<setup_path>/robot.urdf.xacro`` from ``robot.yaml`` right
before spawning.  External repositories are never edited; instead this script
inserts one marker-delimited block of ``<gazebo>`` extensions before the closing
``</robot>`` tag:

  * a 360 degree, 10 Hz GPU LiDAR (720 beams, 25 m) on the LiDAR link, published
    on ``/navsimu/scan_gz`` so the bring-up layer can expose ``/navsimu/scan``
    at the contract rate (upstream clearpath_generator_gz hard-codes 40 Hz);
  * a 100 Hz IMU on the IMU link (upstream J100 IMU runs at 50 Hz), published on
    ``/navsimu/imu_gz``;
  * lowers the generated RealSense rgbd_camera xacro rate to the contract
    camera rate (default 15 Hz instead of the pinned 30 Hz; the contract allows
    15-30 Hz) to cut software-render CPU load on the GPU chroot;
  * contact sensors on the SDF links that carry the robot's collision bodies
    (base_link after fixed-joint lumping, plus the four wheel links), published
    on ``/navsimu/contacts_gz`` for evaluation collision counting.  The Gazebo
    Contact system plugin (loaded by the patched world copy in sim.launch.py)
    republishes these sensor contacts.

Running the script again replaces the previous block, so it is idempotent.
"""
import argparse
import os
import re
import sys

import yaml

BEGIN = '<!-- navsimu:overlay-begin -->'
END = '<!-- navsimu:overlay-end -->'


def _fmt(value):
    return f'{float(value):.6f}'.rstrip('0').rstrip('.')


def build_overlay(cfg):
    """Return the xacro overlay block for the ``overlay`` section of bringup.yaml."""
    overlay = cfg.get('overlay', cfg.get('sensors', {}))
    lidar = overlay.get('lidar', {})
    imu = overlay.get('imu', {})
    contacts = overlay.get('contacts', {})

    parts = [
        f'  {BEGIN}',
        '  <!-- Added at launch time by navsimu_bringup/scripts/attach_overlay.py.',
        '       External Clearpath files are never modified. -->',
    ]

    contact_topic = contacts.get('gz_topic', '/navsimu/contacts_gz')
    contact_rate = _fmt(contacts.get('update_rate_hz', 30.0))
    targets = contacts.get('targets')
    if targets is None:
        # Backwards-compatible shorthand: one collision named <link>_collision per link.
        targets = [{'link': link, 'collisions': [f'{link}_collision']}
                   for link in contacts.get('links', [])]
    for target in targets:
        link = target['link']
        parts.extend([
            f'  <gazebo reference="{link}">',
            f'    <sensor name="navsimu_contact_{link}" type="contact">',
            '      <always_on>true</always_on>',
            f'      <update_rate>{contact_rate}</update_rate>',
            '      <contact>',
        ])
        for collision in target.get('collisions', []):
            parts.append(f'        <collision>{collision}</collision>')
        parts.extend([
            f'        <topic>{contact_topic}</topic>',
            '      </contact>',
            '    </sensor>',
            '  </gazebo>',
        ])

    lidar_link = lidar.get('link', 'lidar2d_0_laser')
    parts.extend([
        f'  <gazebo reference="{lidar_link}">',
        '    <sensor name="navsimu_lidar2d_360" type="gpu_lidar">',
        '      <always_on>true</always_on>',
        f'      <update_rate>{_fmt(lidar.get("rate_hz", 10.0))}</update_rate>',
        '      <visualize>false</visualize>',
        f'      <gz_frame_id>{lidar.get("frame_id", lidar_link)}</gz_frame_id>',
        f'      <topic>{lidar.get("gz_topic", "/navsimu/scan_gz")}</topic>',
        '      <lidar>',
        '        <scan>',
        '          <horizontal>',
        f'            <samples>{int(lidar.get("samples", 720))}</samples>',
        '            <resolution>1</resolution>',
        f'            <min_angle>{_fmt(lidar.get("angle_min", -3.141592653589793))}</min_angle>',
        f'            <max_angle>{_fmt(lidar.get("angle_max", 3.141592653589793))}</max_angle>',
        '          </horizontal>',
        '          <vertical>',
        '            <samples>1</samples>',
        '            <resolution>1</resolution>',
        '            <min_angle>0</min_angle>',
        '            <max_angle>0</max_angle>',
        '          </vertical>',
        '        </scan>',
        '        <range>',
        f'          <min>{_fmt(lidar.get("range_min", 0.10))}</min>',
        f'          <max>{_fmt(lidar.get("range_max", 25.0))}</max>',
        '          <resolution>0.01</resolution>',
        '        </range>',
        '      </lidar>',
        '    </sensor>',
        '  </gazebo>',
    ])

    imu_link = imu.get('link', 'imu_0_link')
    parts.extend([
        f'  <gazebo reference="{imu_link}">',
        '    <sensor name="navsimu_imu" type="imu">',
        '      <always_on>true</always_on>',
        f'      <update_rate>{_fmt(imu.get("rate_hz", 100.0))}</update_rate>',
        f'      <gz_frame_id>{imu.get("frame_id", imu_link)}</gz_frame_id>',
        f'      <topic>{imu.get("gz_topic", "/navsimu/imu_gz")}</topic>',
        '    </sensor>',
        '  </gazebo>',
    ])

    parts.append(f'  {END}')
    return '\n'.join(parts) + '\n'


def strip_existing(text):
    """Remove a previously inserted overlay block (idempotent re-runs)."""
    while BEGIN in text and END in text:
        start = text.index(BEGIN)
        stop = text.index(END, start) + len(END)
        line_start = text.rfind('\n', 0, start)
        line_stop = text.find('\n', stop)
        line_start = 0 if line_start < 0 else line_start
        line_stop = len(text) if line_stop < 0 else line_stop
        text = text[:line_start] + text[line_stop:]
    return text


def apply_overlay(xacro_text, cfg):
    """Return xacro_text with the NaviSimu overlay inserted before </robot>."""
    cleaned = strip_existing(xacro_text)
    overlay = cfg.get('overlay', cfg.get('sensors', {}))
    camera_rate = overlay.get('camera', {}).get('update_rate_hz')
    if camera_rate is not None:
        cleaned = re.sub(
            r'(<xacro:intel_realsense\b[^>]*\bupdate_rate=")[^"]*(")',
            lambda m: m.group(1) + _fmt(camera_rate) + m.group(2),
            cleaned,
        )
    closing = cleaned.rfind('</robot>')
    if closing < 0:
        raise ValueError('no closing </robot> tag in generated description')
    return cleaned[:closing].rstrip('\n') + '\n' + build_overlay(cfg) + cleaned[closing:]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--setup-path', required=True,
                        help='Clearpath setup directory containing robot.urdf.xacro')
    parser.add_argument('--config', required=True,
                        help='Path to navsimu_bringup/config/bringup.yaml')
    args = parser.parse_args(argv)

    xacro_path = os.path.join(args.setup_path, 'robot.urdf.xacro')
    if not os.path.isfile(xacro_path):
        print(f'attach_overlay: missing generated description: {xacro_path}', file=sys.stderr)
        return 1
    with open(args.config, 'r', encoding='utf-8') as handle:
        cfg = yaml.safe_load(handle) or {}
    with open(xacro_path, 'r', encoding='utf-8') as handle:
        text = handle.read()
    updated = apply_overlay(text, cfg)
    tmp_path = xacro_path + '.tmp'
    with open(tmp_path, 'w', encoding='utf-8') as handle:
        handle.write(updated)
    os.replace(tmp_path, xacro_path)
    print(f'attach_overlay: updated {xacro_path}')
    return 0


if __name__ == '__main__':
    sys.exit(main())

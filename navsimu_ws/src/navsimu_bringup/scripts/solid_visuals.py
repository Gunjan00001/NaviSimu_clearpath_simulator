#!/usr/bin/env python3
"""Add solid visual boxes matching shelf/barrier collision geometry to a world SDF.

The upstream warehouse world includes open-shelving visual meshes whose physics
collision is a solid box (shelf_big 2.1x18x6 m, shelf 3.6x0.6x1.8 m, Jersey
Barrier boxes). A 2D LiDAR raycasts the visual meshes, so it sees through the
open rack fronts and clears the physically solid interior as free, letting the
robot plan goals inside walls (TEST-0053). Adding static visual-only boxes with
the exact collision geometry makes LiDAR/camera rendering consistent with
physics without changing any collision geometry. The reference warehouse map
also treats shelf footprints as obstacles with unknown interior.
"""

from __future__ import annotations

import re

_MODEL_BOXES = (
    ('shelf_big', (('shelf', (-0.5, 0.0, 3.0), (2.1, 18.0, 6.0)),)),
    ('shelf', (('shelf', (-0.5, 0.0, 0.9), (3.6, 0.6, 1.8)),)),
    (
        'Jersey Barrier',
        (
            ('barrier_upright', (0.0, 0.0, 0.5715), (4.06542, 0.3063, 1.143)),
            ('barrier_base', (0.0, 0.0, 0.125), (4.06542, 0.8107, 0.25)),
        ),
    ),
)


def _visual_xml(tag: str, pose: tuple[float, float, float], size: tuple[float, float, float]) -> str:
    return (
        f'            <visual name="{tag}">\n'
        f'              <pose>{pose[0]:.5f} {pose[1]:.5f} {pose[2]:.5f} 0 0 0</pose>\n'
        '              <geometry>\n'
        f'                <box><size>{size[0]:.5f} {size[1]:.5f} {size[2]:.5f}</size></box>\n'
        '              </geometry>\n'
        '              <material>\n'
        '                <ambient>0.45 0.45 0.5 1</ambient>\n'
        '                <diffuse>0.45 0.45 0.5 1</diffuse>\n'
        '              </material>\n'
        '            </visual>\n'
    )


def add_solid_shelf_visuals(world_sdf: str) -> str:
    """Return world_sdf with static visual-only boxes for shelf/barrier includes."""
    additions: list[str] = []
    for match in re.finditer(r'<include>(.*?)</include>', world_sdf, re.S):
        block = match.group(1)
        if '-->' in block:
            continue
        uri_m = re.search(r'<uri>\s*([^<]+?)\s*</uri>', block, re.S)
        pose_m = re.search(r'<pose>\s*([^<]+?)\s*</pose>', block)
        name_m = re.search(r'<name>\s*([^<]+?)\s*</name>', block)
        if not uri_m or not pose_m:
            continue
        uri = uri_m.group(1).strip()
        if uri.endswith('/shelf_big') or '/shelf_big/' in uri:
            kind = 'shelf_big'
        elif uri.endswith('/shelf') or '/shelf/' in uri:
            kind = 'shelf'
        elif 'Jersey Barrier' in uri or 'Jersey%20Barrier' in uri:
            kind = 'Jersey Barrier'
        else:
            continue
        boxes = None
        for key, model_boxes in _MODEL_BOXES:
            if key == kind:
                boxes = model_boxes
                break
        if not boxes:
            continue
        pose_vals = [float(x) for x in pose_m.group(1).split()]
        if len(pose_vals) < 6:
            continue
        # Include pose is (x y z roll pitch yaw); our visuals are expressed in
        # the included model's local frame, so reuse the include pose as-is.
        pose_text = ' '.join(f'{v:.6f}' for v in pose_vals[:6])
        name = (name_m.group(1).strip() if name_m else f'obj{len(additions)}')
        safe = re.sub(r'[^A-Za-z0-9_]', '_', name)
        visuals = ''.join(_visual_xml(tag, p, s) for tag, p, s in boxes)
        additions.append(
            f'    <model name="navsimu_solid_{safe}">\n'
            '      <static>true</static>\n'
            f'      <pose>{pose_text}</pose>\n'
            '      <link name="link">\n'
            f'{visuals}'
            '      </link>\n'
            '    </model>\n'
        )
    if not additions:
        return world_sdf
    close = world_sdf.rfind('</world>')
    if close < 0:
        return world_sdf
    return world_sdf[:close] + '\n' + ''.join(additions) + world_sdf[close:]

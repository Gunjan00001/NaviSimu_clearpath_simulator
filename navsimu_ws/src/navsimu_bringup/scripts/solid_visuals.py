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
import struct
import zlib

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


def _png_chunk(tag: bytes, data: bytes) -> bytes:
    return struct.pack('>I', len(data)) + tag + data + struct.pack('>I', zlib.crc32(tag + data) & 0xFFFFFFFF)


def _texture_rgb(seed: int, width: int = 128, height: int = 128):
    """Return a deterministic unique random-block/noise RGB texture array."""
    import numpy as np

    rng = np.random.default_rng(int(seed))
    img = np.empty((height, width, 3), dtype=np.int16)
    base = rng.integers(90, 210, size=3)
    img[:] = base
    # random colour blocks of varying sizes; unique per seed so shelves/barriers
    # never present a repeating periodic pattern to RGB-D feature matching or
    # SLAM loop closure (TEST-0062/0064).
    n_blocks = 90
    for _ in range(n_blocks):
        x0 = int(rng.integers(0, width))
        y0 = int(rng.integers(0, height))
        rw = int(rng.integers(3, max(6, width // 5)))
        rh = int(rng.integers(3, max(6, height // 5)))
        col = rng.integers(8, 248, size=3)
        img[y0 : min(height, y0 + rh), x0 : min(width, x0 + rw)] = col
    # small high-contrast speckles and per-pixel noise for close-up corners
    for _ in range(120):
        x0 = int(rng.integers(0, width))
        y0 = int(rng.integers(0, height))
        rw = int(rng.integers(1, 4))
        rh = int(rng.integers(1, 4))
        col = 15 if rng.random() < 0.5 else 245
        img[y0 : min(height, y0 + rh), x0 : min(width, x0 + rw)] = col
    noise = rng.integers(-30, 31, size=(height, width, 3))
    return np.clip(img + noise, 0, 255).astype(np.uint8)


def _write_png_rgb(path: str, rgb) -> None:
    import os

    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    height, width, _ = rgb.shape
    raw = b''.join(
        b'\x00' + rgb[y].tobytes() for y in range(height)
    )
    png = (
        b'\x89PNG\r\n\x1a\n'
        + _png_chunk(b'IHDR', struct.pack('>IIBBBBB', int(width), int(height), 8, 2, 0, 0, 0))
        + _png_chunk(b'IDAT', zlib.compress(raw, 9))
        + _png_chunk(b'IEND', b'')
    )
    with open(path, 'wb') as fh:
        fh.write(png)


def write_feature_texture(path: str, seed: int = 0, width: int = 128, height: int = 128) -> str:
    """Write one deterministic unique RGB feature texture PNG; return a file:// URI."""
    import os

    _write_png_rgb(path, _texture_rgb(seed, width, height))
    return 'file://' + os.path.abspath(path)


def write_feature_textures(directory: str, count: int = 24) -> list[str]:
    """Write ``count`` unique feature textures into ``directory``; return URIs."""
    import os

    os.makedirs(directory, exist_ok=True)
    uris = []
    for i in range(int(count)):
        path = os.path.join(directory, f'navsimu_shelf_texture_{i:02d}.png')
        uris.append(write_feature_texture(path, seed=1000 + i))
    return uris


def _visual_xml(
    tag: str,
    pose: tuple[float, float, float],
    size: tuple[float, float, float],
    texture_uri: str | None = None,
) -> str:
    if texture_uri:
        material = (
            '              <material>\n'
            '                <ambient>0.5 0.5 0.55 1</ambient>\n'
            '                <diffuse>0.6 0.6 0.65 1</diffuse>\n'
            '                <pbr>\n'
            '                  <metal>\n'
            f'                    <albedo_map>{texture_uri}</albedo_map>\n'
            '                    <roughness>0.85</roughness>\n'
            '                    <metalness>0.0</metalness>\n'
            '                  </metal>\n'
            '                </pbr>\n'
            '              </material>\n'
        )
    else:
        material = (
            '              <material>\n'
            '                <ambient>0.45 0.45 0.5 1</ambient>\n'
            '                <diffuse>0.45 0.45 0.5 1</diffuse>\n'
            '              </material>\n'
        )
    return (
        f'            <visual name="{tag}">\n'
        f'              <pose>{pose[0]:.5f} {pose[1]:.5f} {pose[2]:.5f} 0 0 0</pose>\n'
        '              <geometry>\n'
        f'                <box><size>{size[0]:.5f} {size[1]:.5f} {size[2]:.5f}</size></box>\n'
        '              </geometry>\n'
        f'{material}'
        '            </visual>\n'
    )


def add_solid_shelf_visuals(
    world_sdf: str,
    texture_uri: str | None = None,
    texture_uris: list[str] | tuple[str, ...] | None = None,
) -> str:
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
        if texture_uris:
            uri = texture_uris[len(additions) % len(texture_uris)]
        else:
            uri = texture_uri
        visuals = ''.join(_visual_xml(tag, p, s, uri) for tag, p, s in boxes)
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


def cap_real_time_factor(world_sdf: str, factor: float) -> str:
    """Set the world SDF physics <real_time_factor> to a positive cap <= 1.

    Gazebo's physics system throttles wall-clock execution to this factor; the
    simulated clock and physics step stay unchanged. Used to keep the 30 Hz
    camera stream within the single-core cuVSLAM adapter throughput on the
    shared GPU node for non-headless runs (TEST-0077).
    """
    try:
        value = float(factor)
    except (TypeError, ValueError) as exc:
        raise ValueError(f'real_time_factor must be a number in (0, 1], got {factor!r}') from exc
    if not (0.0 < value <= 1.0):
        raise ValueError(f'real_time_factor must be in (0, 1], got {value!r}')
    replacement = f'<real_time_factor>{value:.6g}</real_time_factor>'
    pattern = re.compile(r'<real_time_factor>\s*[^<]+?\s*</real_time_factor>')
    if pattern.search(world_sdf):
        return pattern.sub(replacement, world_sdf, count=1)
    m = re.search(r'<physics\b[^>]*>', world_sdf)
    if not m:
        raise ValueError('world SDF has no <physics> or <real_time_factor> element')
    tag = m.group(0)
    if tag.rstrip().endswith('/>'):
        open_tag = tag.rstrip()[:-2].rstrip() + '>'
        return (
            world_sdf[:m.start()] + open_tag + '\n      ' + replacement
            + '\n    </physics>' + world_sdf[m.end():]
        )
    return world_sdf[:m.end()] + '\n      ' + replacement + world_sdf[m.end():]

"""Read/write ROS map-server trinary maps (PGM P5 + YAML), no ROS imports."""

from __future__ import annotations

import os

import numpy as np
import yaml

from .mapper_core import FREE, OCCUPIED, UNKNOWN

_PGM_UNKNOWN = 205
_PGM_FREE = 254
_PGM_OCCUPIED = 0
_FILE_TO_OCC = {_PGM_UNKNOWN: UNKNOWN, _PGM_FREE: FREE, _PGM_OCCUPIED: OCCUPIED}


def _next_token(data: bytes, i: int) -> tuple[bytes, int]:
    n = len(data)
    while i < n:
        b = data[i]
        if b in b" \t\r\n":
            i += 1
        elif b == ord("#"):
            while i < n and data[i] not in b"\r\n":
                i += 1
        else:
            break
    j = i
    while j < n and data[j] not in b" \t\r\n#":
        j += 1
    if j == i:
        raise ValueError("unexpected end of PGM header")
    return data[i:j], j


def read_pgm(path: str) -> np.ndarray:
    """Read a binary P5 PGM (maxval <= 255) into a top-row-first uint8 array."""
    with open(path, "rb") as fh:
        data = fh.read()
    i = 0
    magic, i = _next_token(data, i)
    if magic != b"P5":
        raise ValueError("only binary P5 PGM is supported")
    w_tok, i = _next_token(data, i)
    h_tok, i = _next_token(data, i)
    m_tok, i = _next_token(data, i)
    try:
        width, height, maxval = int(w_tok), int(h_tok), int(m_tok)
    except ValueError as exc:
        raise ValueError("invalid PGM dimensions") from exc
    if width <= 0 or height <= 0 or not (0 < maxval <= 255):
        raise ValueError("invalid PGM header values")
    # Exactly one whitespace byte terminates the header (handle CRLF).
    if i >= len(data) or data[i] not in b" \t\r\n":
        raise ValueError("missing PGM header terminator")
    if data[i] == ord("\r") and i + 1 < len(data) and data[i + 1] == ord("\n"):
        i += 2
    else:
        i += 1
    expected = width * height
    payload = data[i : i + expected]
    if len(payload) != expected:
        raise ValueError("truncated PGM pixel data")
    return np.frombuffer(payload, dtype=np.uint8).reshape((height, width)).copy()


def save_occupancy_map(
    occupancy: np.ndarray,
    resolution_m: float,
    origin_xy: tuple[float, float],
    out_dir: str,
) -> tuple[str, str]:
    """Write ``map.pgm`` and ``map.yaml`` into ``out_dir``; returns (yaml_path, pgm_path)."""
    occ = np.asarray(occupancy)
    if occ.ndim != 2:
        raise ValueError("occupancy must be 2D")
    if not np.all(np.isin(occ, [UNKNOWN, FREE, OCCUPIED])):
        raise ValueError("occupancy contains values other than UNKNOWN/FREE/OCCUPIED")
    os.makedirs(out_dir, exist_ok=True)
    h, w = occ.shape
    # PGM top row = max y, so flip the row-0-is-min-y occupancy grid.
    flipped = occ[::-1, :]
    pixels = np.full((h, w), _PGM_UNKNOWN, dtype=np.uint8)
    pixels[flipped == FREE] = _PGM_FREE
    pixels[flipped == OCCUPIED] = _PGM_OCCUPIED
    pgm_path = os.path.join(out_dir, "map.pgm")
    yaml_path = os.path.join(out_dir, "map.yaml")
    header = f"P5\n# CREATOR: navsimu\n{w} {h}\n255\n".encode("ascii")
    with open(pgm_path, "wb") as fh:
        fh.write(header)
        fh.write(pixels.tobytes(order="C"))
    yaml_text = (
        "image: map.pgm\n"
        f"resolution: {float(resolution_m)}\n"
        f"origin: [{float(origin_xy[0])}, {float(origin_xy[1])}, 0.0]\n"
        "negate: 0\n"
        "occupied_thresh: 0.65\n"
        "free_thresh: 0.25\n"
        "mode: trinary\n"
    )
    with open(yaml_path, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(yaml_text)
    return yaml_path, pgm_path


def read_occupancy_yaml(yaml_path: str) -> tuple[np.ndarray, float, tuple[float, float]]:
    """Read a map-server YAML + PGM; returns (trinary occupancy, resolution, origin_xy)."""
    with open(yaml_path, "r", encoding="utf-8") as fh:
        meta = yaml.safe_load(fh)
    if not isinstance(meta, dict):
        raise ValueError("map YAML must be a mapping")
    for key in ("image", "resolution", "origin"):
        if key not in meta:
            raise ValueError(f"map YAML missing key: {key}")
    image_path = str(meta["image"])
    if not os.path.isabs(image_path):
        image_path = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), image_path)
    raw = read_pgm(image_path)
    occupied_thresh = float(meta.get("occupied_thresh", 0.65))
    free_thresh = float(meta.get("free_thresh", 0.25))
    negate = int(meta.get("negate", 0))
    occ = np.full(raw.shape, UNKNOWN, dtype=np.int8)
    for pixel_value in np.unique(raw):
        pv = int(pixel_value)
        if pv == _PGM_UNKNOWN:
            continue
        occ_prob = pv / 255.0 if negate else (255.0 - pv) / 255.0
        if occ_prob > occupied_thresh:
            code = OCCUPIED
        elif occ_prob < free_thresh:
            code = FREE
        else:
            code = UNKNOWN
        occ[raw == pixel_value] = code
    occ = occ[::-1, :].copy()
    origin = meta["origin"]
    if not isinstance(origin, (list, tuple)) or len(origin) < 2:
        raise ValueError("map origin must have at least x and y")
    return occ, float(meta["resolution"]), (float(origin[0]), float(origin[1]))

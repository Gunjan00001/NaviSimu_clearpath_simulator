"""Pure occupancy-grid mapping logic (no ROS imports).

The grid stores log-odds evidence per 5 cm cell. Rows increase with +y and
columns increase with +x; (row, col) cell centres are at
``(origin_x + (col + 0.5) * res, origin_y + (row + 0.5) * res)``.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from scipy import ndimage

UNKNOWN = -1
FREE = 0
OCCUPIED = 100

_EPS = 1e-6


@dataclass(frozen=True)
class MapperParams:
    resolution_m: float = 0.05
    # TEST-0140: occupancy hits 0.85 -> 1.20 so a single barrier/shelf return
    # is not erased by one stray free ray (log-odds 1.20-0.40 = 0.80 > 0.70).
    log_odds_occupied_hit: float = 1.20
    log_odds_free_hit: float = -0.40
    occupied_threshold: float = 0.70
    free_threshold: float = -0.40
    log_odds_clip: float = 4.0
    initial_half_extent_m: float = 30.0
    # Free rays stop this far short of a measured endpoint. Localization jitter
    # of ~1-3 cm can move endpoints between adjacent 5 cm cells; without this
    # margin, rays from another scan traverse the previous endpoint cell as
    # free and erase thin walls/shelf faces (TEST-0054).
    # TEST-0140: 0.10 -> 0.15 m to protect thin obstacle faces against grazing
    # free rays under map-frame jitter.
    free_space_margin_m: float = 0.15


@dataclass(frozen=True)
class WarehouseBounds:
    """Known rectangular building envelope in the robot's map frame.

    This is only the warehouse's outer dimensions (a coarse building envelope),
    never an interior floor plan: shelves, racks, people, and open doorways
    must still be discovered by the robot's sensors.  Cells whose centres fall
    outside this rectangle are clipped to blocked in the published navigation
    map and planning grid so exploration cannot chase or drive into unbounded
    exterior space through an open doorway.
    """

    x_min_m: float
    x_max_m: float
    y_min_m: float
    y_max_m: float

    def __post_init__(self) -> None:
        values = (self.x_min_m, self.x_max_m, self.y_min_m, self.y_max_m)
        if not all(math.isfinite(float(v)) for v in values):
            raise ValueError("warehouse bounds must be finite")
        if not float(self.x_min_m) < float(self.x_max_m):
            raise ValueError("warehouse x_min_m must be less than x_max_m")
        if not float(self.y_min_m) < float(self.y_max_m):
            raise ValueError("warehouse y_min_m must be less than y_max_m")

    @property
    def width_m(self) -> float:
        return float(self.x_max_m) - float(self.x_min_m)

    @property
    def height_m(self) -> float:
        return float(self.y_max_m) - float(self.y_min_m)

    def contains(self, x: float, y: float, inset_m: float = 0.0) -> bool:
        inset = float(inset_m)
        if inset < 0.0 or 2.0 * inset > self.width_m or 2.0 * inset > self.height_m:
            return False
        return bool(
            self.x_min_m + inset <= x <= self.x_max_m - inset
            and self.y_min_m + inset <= y <= self.y_max_m - inset
        )

    def inside_cell_centers(
        self,
        origin_xy: tuple[float, float],
        resolution_m: float,
        shape: tuple[int, int],
    ) -> np.ndarray:
        rows, cols = int(shape[0]), int(shape[1])
        res = float(resolution_m)
        xs = float(origin_xy[0]) + (np.arange(cols, dtype=np.float64) + 0.5) * res
        ys = float(origin_xy[1]) + (np.arange(rows, dtype=np.float64) + 0.5) * res
        inside_x = (xs >= self.x_min_m) & (xs <= self.x_max_m)
        inside_y = (ys >= self.y_min_m) & (ys <= self.y_max_m)
        return inside_y[:, None] & inside_x[None, :]


def clip_occupancy_to_bounds(
    occupancy: np.ndarray,
    origin_xy: tuple[float, float],
    resolution_m: float,
    bounds: WarehouseBounds,
) -> np.ndarray:
    """Return a copy of ``occupancy`` with everything outside ``bounds`` blocked.

    Interior cells (free, occupied, or unknown) are preserved exactly.  The
    returned array is safe to use for the published navigation map and for
    frontier planning, where unknown cells outside the building must not count
    as unexplored warehouse.
    """
    arr = np.asarray(occupancy, dtype=np.int8)
    if arr.ndim != 2:
        raise ValueError("occupancy must be 2D")
    if float(resolution_m) <= 0.0:
        raise ValueError("resolution_m must be positive")
    inside = bounds.inside_cell_centers(origin_xy, float(resolution_m), arr.shape)
    clipped = arr.copy()
    clipped[~inside] = OCCUPIED
    return clipped


def known_area_within_bounds(
    occupancy: np.ndarray,
    origin_xy: tuple[float, float],
    resolution_m: float,
    bounds: WarehouseBounds,
) -> float:
    """Known (free or occupied) interior area in m^2, excluding clipped exterior.

    ``clip_occupancy_to_bounds`` fills the exterior with occupied cells to
    fence navigation. Those artificial exterior cells must not count as new
    exploration progress, so only cells inside ``bounds`` are summed.
    """
    arr = np.asarray(occupancy, dtype=np.int8)
    if arr.ndim != 2:
        raise ValueError("occupancy must be 2D")
    res = float(resolution_m)
    if res <= 0.0:
        raise ValueError("resolution_m must be positive")
    inside = bounds.inside_cell_centers(origin_xy, res, arr.shape)
    return float(np.count_nonzero((arr >= 0) & inside) * res * res)


def correction_exceeds(
    dx_m: float,
    dy_m: float,
    dyaw_rad: float,
    translation_threshold_m: float = 0.025,
    yaw_threshold_rad: float = math.radians(0.5),
) -> bool:
    """Return True when a planar correction reaches either threshold (inclusive)."""
    dyaw = wrap_angle(dyaw_rad)
    return bool(
        math.hypot(dx_m, dy_m) + _EPS >= translation_threshold_m
        or abs(dyaw) + _EPS >= yaw_threshold_rad
    )


def wrap_angle(angle_rad: float) -> float:
    """Wrap an angle to (-pi, pi]."""
    wrapped = (angle_rad + math.pi) % (2.0 * math.pi) - math.pi
    if wrapped <= -math.pi:
        wrapped += 2.0 * math.pi
    return wrapped


def _compose_2d(a: tuple[float, float, float], b: tuple[float, float, float]) -> tuple[float, float, float]:
    """Return a o b for planar transforms (x, y, yaw)."""
    ax, ay, ayaw = a
    bx, by, byaw = b
    c, s = math.cos(ayaw), math.sin(ayaw)
    return (ax + c * bx - s * by, ay + s * bx + c * by, wrap_angle(ayaw + byaw))


def _inverse_2d(p: tuple[float, float, float]) -> tuple[float, float, float]:
    x, y, yaw = p
    c, s = math.cos(yaw), math.sin(yaw)
    return (-c * x - s * y, s * x - c * y, wrap_angle(-yaw))


def stabilized_map_to_scan(
    applied_map_to_odom: tuple[float, float, float],
    current_map_to_odom: tuple[float, float, float],
    current_map_to_scan: tuple[float, float, float],
) -> tuple[float, float, float]:
    """Project the scan into the grid frame at the last applied correction.

    The occupancy grid is drawn in the map frame at ``applied_map_to_odom``.
    Current ``map->scan`` (from TF) uses the live ``current_map_to_odom`` which
    may jitter by tens of cm between pose-graph updates. Convert scan through
    the odom frame (``odom->scan = inv(current_map_to_odom) o current_map_to_scan``)
    and re-apply the grid's applied correction so scan insertion stays in the
    same stable frame (TEST-0143: diag25 map->odom oscillated +-0.11 m and
    warped/eroded the grid; sealing with sub-threshold changes ignored and
    scans inserted in the applied frame keeps the map crisp).
    """
    odom_to_scan = _compose_2d(_inverse_2d(current_map_to_odom), current_map_to_scan)
    return _compose_2d(applied_map_to_odom, odom_to_scan)


class CorrectionTracker:
    """Track the map->odom correction at which the current grid was drawn.

    ``update`` returns a planar delta only when the correction since the last
    applied one reaches the threshold. Small corrections accumulate; repeating
    the same transform returns None, so the grid never shifts twice.
    """

    def __init__(
        self,
        translation_threshold_m: float = 0.025,
        yaw_threshold_rad: float = math.radians(0.5),
    ) -> None:
        self.translation_threshold_m = float(translation_threshold_m)
        self.yaw_threshold_rad = float(yaw_threshold_rad)
        self._applied: tuple[float, float, float] | None = None

    def update(self, current_xyyaw: tuple[float, float, float]) -> tuple[float, float, float] | None:
        current = (float(current_xyyaw[0]), float(current_xyyaw[1]), wrap_angle(float(current_xyyaw[2])))
        if self._applied is None:
            self._applied = current
            return None
        delta = _compose_2d(current, _inverse_2d(self._applied))
        if correction_exceeds(
            delta[0],
            delta[1],
            delta[2],
            translation_threshold_m=self.translation_threshold_m,
            yaw_threshold_rad=self.yaw_threshold_rad,
        ):
            self._applied = current
            return delta
        return None


def _ray_cells(
    origin_xy: tuple[float, float],
    angle: float,
    length_m: float,
    origin_xy_grid: tuple[float, float],
    resolution_m: float,
) -> list[tuple[int, int]]:
    """Cells crossed by a segment from ``origin_xy`` along ``angle`` for ``length_m``.

    Uses Amanatides-Woo voxel traversal. The origin cell is included; the cell
    containing the endpoint is included when the segment reaches it.
    """
    if length_m <= 0.0:
        return []
    ox, oy = origin_xy_grid
    x0, y0 = origin_xy
    x1 = x0 + math.cos(angle) * length_m
    y1 = y0 + math.sin(angle) * length_m

    col = math.floor((x0 - ox) / resolution_m)
    row = math.floor((y0 - oy) / resolution_m)
    cells = [(row, col)]

    dx = x1 - x0
    dy = y1 - y0
    inf = float("inf")
    step_x = 1 if dx > 0 else (-1 if dx < 0 else 0)
    step_y = 1 if dy > 0 else (-1 if dy < 0 else 0)

    if dx != 0.0:
        next_x = ox + (col + (1 if dx > 0 else 0)) * resolution_m
        t_max_x = (next_x - x0) / dx
        t_delta_x = resolution_m / abs(dx)
    else:
        t_max_x = inf
        t_delta_x = inf

    if dy != 0.0:
        next_y = oy + (row + (1 if dy > 0 else 0)) * resolution_m
        t_max_y = (next_y - y0) / dy
        t_delta_y = resolution_m / abs(dy)
    else:
        t_max_y = inf
        t_delta_y = inf

    # Safety bound: a ray of length L crosses at most ~2L/res + 4 cells.
    max_steps = int(math.ceil(length_m / resolution_m)) * 2 + 8
    for _ in range(max_steps):
        if t_max_x < t_max_y:
            if t_max_x > 1.0 + 1e-12:
                break
            col += step_x
            t_max_x += t_delta_x
        else:
            if t_max_y > 1.0 + 1e-12:
                break
            row += step_y
            t_max_y += t_delta_y
        cells.append((row, col))
    return cells


class LogOddsGrid:
    """Growing log-odds occupancy grid in map coordinates."""

    def __init__(
        self,
        params: MapperParams | None = None,
        origin_xy: tuple[float, float] = (0.0, 0.0),
        size_px: tuple[int, int] = (1200, 1200),
    ) -> None:
        self.params = params or MapperParams()
        rows, cols = int(size_px[0]), int(size_px[1])
        if rows <= 0 or cols <= 0:
            raise ValueError("size_px must be positive")
        self.origin_xy = (float(origin_xy[0]), float(origin_xy[1]))
        self.log_odds = np.zeros((rows, cols), dtype=np.float32)

    @classmethod
    def centered(
        cls,
        center_xy: tuple[float, float],
        params: MapperParams | None = None,
        half_extent_m: float | None = None,
    ) -> "LogOddsGrid":
        p = params or MapperParams()
        half = p.initial_half_extent_m if half_extent_m is None else float(half_extent_m)
        side = max(4, int(math.ceil((2.0 * half) / p.resolution_m)))
        origin = (center_xy[0] - (side * p.resolution_m) / 2.0, center_xy[1] - (side * p.resolution_m) / 2.0)
        return cls(p, origin_xy=origin, size_px=(side, side))

    @property
    def resolution_m(self) -> float:
        return self.params.resolution_m

    @property
    def shape(self) -> tuple[int, int]:
        return self.log_odds.shape

    @property
    def cols(self) -> int:
        return self.log_odds.shape[1]

    @property
    def rows(self) -> int:
        return self.log_odds.shape[0]

    def world_to_cell(self, x: float, y: float) -> tuple[int, int]:
        col = math.floor((x - self.origin_xy[0]) / self.resolution_m)
        row = math.floor((y - self.origin_xy[1]) / self.resolution_m)
        return row, col

    def cell_to_world(self, row: int, col: int) -> tuple[float, float]:
        return (
            self.origin_xy[0] + (col + 0.5) * self.resolution_m,
            self.origin_xy[1] + (row + 0.5) * self.resolution_m,
        )

    def ensure_world_bounds(self, min_xy: tuple[float, float], max_xy: tuple[float, float]) -> None:
        """Grow the grid so it contains the given world bounds, preserving cell values."""
        res = self.resolution_m
        ox, oy = self.origin_xy
        rows, cols = self.log_odds.shape
        col0 = min(0, math.floor((min_xy[0] - ox) / res))
        row0 = min(0, math.floor((min_xy[1] - oy) / res))
        col1 = max(cols, math.ceil((max_xy[0] - ox) / res))
        row1 = max(rows, math.ceil((max_xy[1] - oy) / res))
        new_cols = col1 - col0
        new_rows = row1 - row0
        if new_cols == cols and new_rows == rows:
            return
        grown = np.zeros((new_rows, new_cols), dtype=np.float32)
        r_off = -row0
        c_off = -col0
        grown[r_off : r_off + rows, c_off : c_off + cols] = self.log_odds
        self.log_odds = grown
        self.origin_xy = (ox + col0 * res, oy + row0 * res)

    def integrate_scan(
        self,
        origin_xy: tuple[float, float],
        yaw: float,
        ranges,
        angle_min: float,
        angle_increment: float,
        range_min: float,
        range_max: float,
    ) -> None:
        """Insert one planar LiDAR scan into the log-odds grid."""
        r_arr = np.asarray(ranges, dtype=np.float64).reshape(-1)
        if r_arr.size == 0:
            return
        valid = np.isfinite(r_arr) & (r_arr >= float(range_min)) & (r_arr > 0.0)
        if not np.any(valid):
            return
        p = self.params
        max_range = float(range_max) if np.isfinite(range_max) and range_max > 0.0 else float("inf")
        rows, cols = self.log_odds.shape
        margin_cells = max(0, int(math.ceil(p.free_space_margin_m / self.resolution_m - 1e-9)))

        free_hits: dict[tuple[int, int], int] = {}
        occupied_hits: dict[tuple[int, int], int] = {}

        for idx in np.nonzero(valid)[0]:
            r = float(r_arr[idx])
            angle = float(angle_min + idx * angle_increment) + float(yaw)
            has_endpoint = r <= max_range
            length = r if has_endpoint else max_range
            if not math.isfinite(length) or length <= 0.0:
                continue
            cells = _ray_cells(origin_xy, angle, length, self.origin_xy, self.resolution_m)
            if not cells:
                continue
            if has_endpoint:
                # Drop the endpoint cell and a short strip before it so pose
                # jitter cannot turn an occupied surface into free space.
                free_cells = cells[: max(0, len(cells) - 1 - margin_cells)]
            else:
                free_cells = cells
            for cell in free_cells:
                rr, cc = cell
                if 0 <= rr < rows and 0 <= cc < cols:
                    free_hits[cell] = free_hits.get(cell, 0) + 1
            if has_endpoint:
                rr, cc = cells[-1]
                if 0 <= rr < rows and 0 <= cc < cols:
                    occupied_hits[(rr, cc)] = occupied_hits.get((rr, cc), 0) + 1

        delta = np.zeros_like(self.log_odds, dtype=np.float32)
        for (rr, cc), count in free_hits.items():
            delta[rr, cc] += count * p.log_odds_free_hit
        for (rr, cc), count in occupied_hits.items():
            delta[rr, cc] += count * p.log_odds_occupied_hit
        np.clip(self.log_odds + delta, -p.log_odds_clip, p.log_odds_clip, out=self.log_odds)

    def apply_correction(self, dx_m: float, dy_m: float, dyaw_rad: float) -> None:
        """Rigidly shift existing evidence by p' = R(dyaw) p + [dx, dy]."""
        if dx_m == 0.0 and dy_m == 0.0 and dyaw_rad == 0.0:
            return
        rows, cols = self.log_odds.shape
        res = self.resolution_m
        ox, oy = self.origin_xy
        x = ox + (np.arange(cols, dtype=np.float64) + 0.5) * res
        y = oy + (np.arange(rows, dtype=np.float64) + 0.5) * res
        xx, yy = np.meshgrid(x, y)
        # Inverse of p' = R(dyaw) p + t: p = R(-dyaw) (p' - t)
        c, s = math.cos(-dyaw_rad), math.sin(-dyaw_rad)
        qx = xx - dx_m
        qy = yy - dy_m
        old_x = c * qx - s * qy
        old_y = s * qx + c * qy
        col_f = (old_x - ox) / res - 0.5
        row_f = (old_y - oy) / res - 0.5
        # TEST-0140: nearest-neighbour resampling (order=0) preserves the
        # amplitude of 1-cell-wide barrier/shelf faces; bilinear warping
        # (order=1) smeared them below the occupied threshold across hundreds
        # of small pose-graph corrections (TEST-0139 diag24 mapped only
        # 2,679 occupied cells and lost most barrier/shelf faces).
        warped = ndimage.map_coordinates(
            self.log_odds.astype(np.float64),
            [row_f, col_f],
            order=0,
            mode="constant",
            cval=0.0,
            prefilter=False,
        )
        self.log_odds = np.clip(warped, -self.params.log_odds_clip, self.params.log_odds_clip).astype(np.float32)

    def occupancy(self) -> np.ndarray:
        """Return trinary occupancy: UNKNOWN (-1), FREE (0), OCCUPIED (100)."""
        p = self.params
        occ = np.full(self.log_odds.shape, UNKNOWN, dtype=np.int8)
        occ[self.log_odds <= p.free_threshold + _EPS] = FREE
        occ[self.log_odds >= p.occupied_threshold - _EPS] = OCCUPIED
        return occ


def coarsen_occupancy(occ: np.ndarray, factor: int = 2) -> np.ndarray:
    """Conservatively combine factor x factor blocks of trinary occupancy.

    Any occupied fine cell -> occupied; else all free -> free; else unknown.
    Pads only the high end with UNKNOWN when dimensions are not multiples.
    """
    arr = np.asarray(occ)
    if arr.ndim != 2:
        raise ValueError("occupancy must be 2D")
    factor = int(factor)
    if factor < 1:
        raise ValueError("factor must be >= 1")
    if factor == 1:
        return arr.astype(np.int8, copy=True)
    h, w = arr.shape
    pad_h = (-h) % factor
    pad_w = (-w) % factor
    if pad_h or pad_w:
        arr = np.pad(arr, ((0, pad_h), (0, pad_w)), mode="constant", constant_values=UNKNOWN)
    hh, ww = arr.shape[0] // factor, arr.shape[1] // factor
    blocks = arr.reshape(hh, factor, ww, factor).transpose(0, 2, 1, 3).reshape(hh, ww, factor * factor)
    out = np.full((hh, ww), UNKNOWN, dtype=np.int8)
    out[np.all(blocks == FREE, axis=2)] = FREE
    out[np.any(blocks == OCCUPIED, axis=2)] = OCCUPIED
    return out

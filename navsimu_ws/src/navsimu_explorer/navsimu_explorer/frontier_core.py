"""Pure frontier-based exploration planner (no ROS imports).

The planner works on a 0.1 m planning grid derived from the 0.05 m occupancy
grid. It finds frontier clusters (known-free cells touching unknown cells),
generates safe reachable viewpoints, estimates information gain with a virtual
360 degree scan, and returns the highest-utility goal.
"""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass

import numpy as np
from scipy import ndimage

from .mapper_core import (
    FREE,
    OCCUPIED,
    UNKNOWN,
    WarehouseBounds,
    clip_occupancy_to_bounds,
    coarsen_occupancy,
)

_EPS = 1e-9
_FOUR_CONN = np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]], dtype=np.int32)


@dataclass(frozen=True)
class PlannerParams:
    coarse_factor: int = 2
    robot_radius_m: float = 0.35
    safety_margin_m: float = 0.15
    preferred_clearance_m: float = 0.80
    sensor_range_m: float = 12.0
    candidate_lattice_m: float = 0.5
    max_candidates: int = 64
    rays: int = 72
    main_min_cluster_cells: int = 3
    # TEST-0145: cleanup was a low-gain mop-up (1 cell / 0.1 m2). With the
    # TEST-0140/0142/0143 mapper+seal fixes, main exploration now finishes at
    # ~99.5% coverage but cleanup still ground through >15 sub-0.9 m2 speckle
    # clusters near shelves (30+ m away, projected >700 s), blocking FINISHED.
    # Cleanup is now a bounded safety net for meaningful leftovers only.
    cleanup_min_cluster_cells: int = 3
    main_min_gain_m2: float = 0.5
    cleanup_min_gain_m2: float = 1.5
    # TEST-0132: nearest-frontier cap/travel experiment (max_gain 3 m2,
    # travel 0.5/m) caused 0.5 m micro-goals because the nearest frontier
    # viewpoint was always a 0.5 m lattice step ahead; reverted to the
    # validated gain-based utility (travel 0.20, uncapped gain). Combined with
    # fast invalid abort + 75 s timeout + failed-cluster retirement, the
    # validated gain-based planner retains time saved from failed/invalid goals.
    travel_weight: float = 0.20
    clearance_weight: float = 0.50
    # TEST-0124/0126 live diag18/19: phantom-frontier challengers near the
    # north unknown band (scores 27.9-28.3) preempted the productive north-
    # opening goals (scores 15.4-16.7) under margins 0.25 and 0.75, then
    # immediately became invalid; retiring their clusters removed the north
    # frontier and left the north strip/west corridor unvisited. A 1.25 margin
    # (challenger must score >= 2.25x current for 3 consecutive replans) blocks
    # those 1.7-1.85x phantom preemptions while still allowing genuine >2.25x
    # improvements. The 1 m viewpoint blacklist / no-radial-dead-zone rule is
    # unchanged; viewpoint_clearance_buffer_m reduces marginal invalid goals.
    blacklist_radius_m: float = 1.0
    switch_margin: float = 1.25
    switch_confirmations: int = 3
    # TEST-0138: raised 0.15 -> 0.25 m (prefer clearance >=0.85 m) after
    # diag23 lost 439 s to 16 viewpoint-invalid aborts; fallback to exact
    # min_clearance still preserves tight passages.
    viewpoint_clearance_buffer_m: float = 0.25
    replan_period_s: float = 1.0
    arrival_settle_s: float = 1.0
    # TEST-0129: longest successful goal observed in full runs was 65 sim s
    # (diag19); 120 s timeouts on unreachable west-cluster goals burned 702 s
    # in diag20. 75 s leaves margin for legitimate cross-warehouse goals while
    # cutting stuck-goal cost; failed clusters are also retired once.
    goal_timeout_s: float = 75.0
    # TEST-0136: diag22c finished coverage 0.9467 (3.6 m2 short) but lost
    # 447 sim s to six 75 s timeouts (five consecutive stuck goals around
    # (4.55,-8.6..-13.6)). Abort a goal as stalled when the robot makes no
    # >=0.5 m approach progress toward its viewpoint for 25 s sim; the failed
    # cluster is retired once, freeing time to cover the remaining north-west
    # strip/west pockets and finish before 1800 s.
    stall_timeout_s: float = 25.0
    stall_progress_m: float = 0.5
    # TEST-0142: after the TEST-0140 mapper fix the 0.15 m free-space ray margin
    # and occlusion speckles left a permanent UNKNOWN halo around every mapped
    # obstacle; every FREE cell touching that halo became a tiny frontier
    # cluster (diag25: 407 clusters, 289 >= 3 cells; mission covered 99.7% by
    # t~1200 s but kept chasing 1-4 m2 phantom clusters and would hit the
    # deadline). Seal UNKNOWN cells within 0.30 m of OCCUPIED and tiny UNKNOWN
    # components <= 5 planning cells (0.05 m2) to OCCUPIED before frontier
    # detection/gain; FREE mask and passability are unchanged.
    frontier_halo_radius_m: float = 0.30
    min_unknown_component_cells: int = 5

    @property
    def min_clearance_m(self) -> float:
        return self.robot_radius_m + self.safety_margin_m


@dataclass
class PlanningGrid:
    occupancy: np.ndarray
    resolution_m: float
    origin_xy: tuple[float, float]

    def world_to_cell(self, x: float, y: float) -> tuple[int, int]:
        col = math.floor((x - self.origin_xy[0]) / self.resolution_m)
        row = math.floor((y - self.origin_xy[1]) / self.resolution_m)
        return row, col

    def cell_to_world(self, row: int, col: int) -> tuple[float, float]:
        return (
            self.origin_xy[0] + (col + 0.5) * self.resolution_m,
            self.origin_xy[1] + (row + 0.5) * self.resolution_m,
        )


@dataclass(frozen=True)
class FrontierCluster:
    id: int
    cells: tuple[tuple[int, int], ...]
    centroid_xy: tuple[float, float]


@dataclass(frozen=True)
class Viewpoint:
    row: int
    col: int
    x: float
    y: float
    yaw: float
    path_distance_m: float
    clearance_m: float
    gain_m2: float
    score: float


@dataclass(frozen=True)
class GoalDecision:
    viewpoint: Viewpoint
    cluster: FrontierCluster
    cleanup: bool
    # World coordinates of the frontier cluster's free cells at decision time.
    # The mission uses these to retire a cluster if visiting it yields no new
    # map information (e.g. an open boundary where LiDAR returns no echoes).
    cluster_world_cells: tuple[tuple[float, float], ...] = ()


def gain_threshold(params: PlannerParams, cleanup: bool) -> float:
    return params.cleanup_min_gain_m2 if cleanup else params.main_min_gain_m2


def min_cluster_cells(params: PlannerParams, cleanup: bool) -> int:
    return params.cleanup_min_cluster_cells if cleanup else params.main_min_cluster_cells


def build_planning_grid(
    fine_occupancy: np.ndarray,
    fine_origin_xy: tuple[float, float],
    fine_resolution_m: float,
    factor: int = 2,
) -> PlanningGrid:
    arr = np.asarray(fine_occupancy, dtype=np.int8)
    if arr.ndim != 2:
        raise ValueError("fine_occupancy must be 2D")
    factor = int(factor)
    if factor < 1:
        raise ValueError("factor must be >= 1")
    pad_h = (-arr.shape[0]) % factor
    pad_w = (-arr.shape[1]) % factor
    if pad_h or pad_w:
        arr = np.pad(arr, ((0, pad_h), (0, pad_w)), mode="constant", constant_values=UNKNOWN)
    return PlanningGrid(
        occupancy=coarsen_occupancy(arr, factor),
        resolution_m=fine_resolution_m * factor,
        origin_xy=(float(fine_origin_xy[0]), float(fine_origin_xy[1])),
    )


def clip_planning_grid_to_bounds(grid: PlanningGrid, bounds: WarehouseBounds) -> PlanningGrid:
    """Clip a planning grid to the building envelope without touching interior cells."""
    return PlanningGrid(
        occupancy=clip_occupancy_to_bounds(
            grid.occupancy, grid.origin_xy, grid.resolution_m, bounds
        ),
        resolution_m=grid.resolution_m,
        origin_xy=grid.origin_xy,
    )


def seal_unknown_near_obstacles(
    grid: PlanningGrid,
    halo_radius_m: float = 0.30,
    min_unknown_component_cells: int = 5,
) -> PlanningGrid:
    """Return a copy of ``grid`` with obstacle-halo and speckle UNKNOWN sealed.

    The mapper's free-space ray margin leaves a thin UNKNOWN band around every
    observed obstacle face, and occlusions leave isolated tiny UNKNOWN holes in
    known free space. Both touch FREE cells and otherwise appear as permanent
    frontier clusters with small virtual-scan gain. Unknown cells within
    ``halo_radius_m`` of a known OCCUPIED cell and 8-connected UNKNOWN
    components of at most ``min_unknown_component_cells`` cells are converted
    to OCCUPIED. The FREE mask (hence clearance and passability) is unchanged.
    """
    occ = np.asarray(grid.occupancy, dtype=np.int8)
    out = occ.copy()
    halo = float(halo_radius_m)
    if halo > 0.0 and np.any(occ == OCCUPIED):
        radius_cells = int(math.ceil(halo / grid.resolution_m - 1e-9))
        y, x = np.ogrid[-radius_cells : radius_cells + 1, -radius_cells : radius_cells + 1]
        disk = (x * x + y * y) <= radius_cells * radius_cells
        near_obstacle = ndimage.binary_dilation(occ == OCCUPIED, structure=disk)
        out[(out == UNKNOWN) & near_obstacle] = OCCUPIED
    min_cells = int(min_unknown_component_cells)
    if min_cells > 0 and np.any(out == UNKNOWN):
        labels, _ = ndimage.label(out == UNKNOWN, structure=np.ones((3, 3), dtype=np.int32))
        sizes = np.bincount(labels.ravel())
        small = np.where((sizes > 0) & (sizes <= min_cells))[0]
        if small.size:
            out[np.isin(labels, small)] = OCCUPIED
    return PlanningGrid(occupancy=out, resolution_m=grid.resolution_m, origin_xy=grid.origin_xy)


def compute_clearance(grid: PlanningGrid) -> np.ndarray:
    """Euclidean distance (metres) to the nearest cell that is not known-free."""
    return ndimage.distance_transform_edt(
        grid.occupancy == FREE, sampling=grid.resolution_m
    ).astype(np.float64)


def passable_mask(grid: PlanningGrid, clearance: np.ndarray, min_clearance_m: float) -> np.ndarray:
    return (grid.occupancy == FREE) & (clearance + _EPS >= min_clearance_m)


def detect_frontiers(
    grid: PlanningGrid,
    ignored_frontier: np.ndarray | None = None,
) -> list[FrontierCluster]:
    occ = grid.occupancy
    free = occ == FREE
    unknown = occ == UNKNOWN
    touches_unknown = ndimage.binary_dilation(unknown, structure=np.ones((3, 3), dtype=bool))
    frontier = free & touches_unknown
    if ignored_frontier is not None:
        ignored = np.asarray(ignored_frontier, dtype=bool)
        if ignored.shape != frontier.shape:
            raise ValueError("ignored_frontier must match the planning grid shape")
        frontier &= ~ignored
    labels, count = ndimage.label(frontier, structure=np.ones((3, 3), dtype=np.int32))
    clusters: list[FrontierCluster] = []
    for label in range(1, int(count) + 1):
        cells_arr = np.argwhere(labels == label)
        if cells_arr.size == 0:
            continue
        order = np.lexsort((cells_arr[:, 1], cells_arr[:, 0]))
        cells_arr = cells_arr[order]
        cells = tuple((int(r), int(c)) for r, c in cells_arr)
        xs = [grid.origin_xy[0] + (c + 0.5) * grid.resolution_m for _, c in cells]
        ys = [grid.origin_xy[1] + (r + 0.5) * grid.resolution_m for r, _ in cells]
        clusters.append(
            FrontierCluster(
                id=label,
                cells=cells,
                centroid_xy=(float(np.mean(xs)), float(np.mean(ys))),
            )
        )
    return clusters


def shortest_paths(grid: PlanningGrid, passable: np.ndarray, start_xy: tuple[float, float]) -> np.ndarray:
    """8-connected Dijkstra over passable cells; returns metres, inf if unreachable.

    Diagonal moves are forbidden when either orthogonal neighbour is blocked,
    so paths never cut through obstacle corners.
    """
    passable = np.asarray(passable, dtype=bool)
    h, w = passable.shape
    dist = np.full((h, w), np.inf, dtype=np.float64)
    sr, sc = grid.world_to_cell(start_xy[0], start_xy[1])
    if not (0 <= sr < h and 0 <= sc < w) or not passable[sr, sc]:
        return dist
    res = grid.resolution_m
    straight = res
    diagonal = res * math.sqrt(2.0)
    dist[sr, sc] = 0.0
    heap: list[tuple[float, int, int]] = [(0.0, sr, sc)]
    neighbours = (
        (-1, 0, straight),
        (1, 0, straight),
        (0, -1, straight),
        (0, 1, straight),
        (-1, -1, diagonal),
        (-1, 1, diagonal),
        (1, -1, diagonal),
        (1, 1, diagonal),
    )
    while heap:
        d, r, c = heapq.heappop(heap)
        if d > dist[r, c] + 1e-12:
            continue
        for dr, dc, cost in neighbours:
            nr, nc = r + dr, c + dc
            if not (0 <= nr < h and 0 <= nc < w) or not passable[nr, nc]:
                continue
            if dr != 0 and dc != 0:
                if not (passable[r + dr, c] and passable[r, c + dc]):
                    continue
            nd = d + cost
            if nd + 1e-12 < dist[nr, nc]:
                dist[nr, nc] = nd
                heapq.heappush(heap, (nd, nr, nc))
    return dist


def _gain_cells(
    grid: PlanningGrid, row: int, col: int, sensor_range_m: float, rays: int
) -> set[tuple[int, int]]:
    occ = grid.occupancy
    h, w = occ.shape
    max_t = float(sensor_range_m) / grid.resolution_m
    if not (0 <= row < h and 0 <= col < w) or occ[row, col] != FREE:
        return set()
    unknown_cells: set[tuple[int, int]] = set()
    inf = float("inf")
    max_steps = int(math.ceil(max_t)) * 2 + 8
    for k in range(int(rays)):
        angle = 2.0 * math.pi * k / float(rays)
        dx = math.cos(angle)
        dy = math.sin(angle)
        cr, cc = row, col
        step_c = 1 if dx > 0 else (-1 if dx < 0 else 0)
        step_r = 1 if dy > 0 else (-1 if dy < 0 else 0)
        if dx != 0.0:
            next_x = cc + 1 if dx > 0 else cc
            tmax_x = (next_x - (cc + 0.5)) / dx
            tdelta_x = 1.0 / abs(dx)
        else:
            tmax_x = inf
            tdelta_x = inf
        if dy != 0.0:
            next_y = cr + 1 if dy > 0 else cr
            tmax_y = (next_y - (cr + 0.5)) / dy
            tdelta_y = 1.0 / abs(dy)
        else:
            tmax_y = inf
            tdelta_y = inf
        for _ in range(max_steps):
            if tmax_x < tmax_y - 1e-12:
                t = tmax_x
                cc += step_c
                tmax_x += tdelta_x
            elif tmax_y < tmax_x - 1e-12:
                t = tmax_y
                cr += step_r
                tmax_y += tdelta_y
            else:
                t = tmax_x
                cc += step_c
                cr += step_r
                tmax_x += tdelta_x
                tmax_y += tdelta_y
            if t > max_t + 1e-9:
                break
            if not (0 <= cr < h and 0 <= cc < w):
                break
            value = occ[cr, cc]
            if value == OCCUPIED:
                break
            if value == UNKNOWN:
                unknown_cells.add((cr, cc))
    return unknown_cells


def information_gain_m2(grid: PlanningGrid, row: int, col: int, params: PlannerParams) -> float:
    """Area of distinct unknown cells hit by a virtual 360 degree scan."""
    cells = _gain_cells(grid, row, col, params.sensor_range_m, params.rays)
    return float(len(cells) * (grid.resolution_m**2))


def score_viewpoint(gain_m2: float, path_distance_m: float, clearance_m: float, params: PlannerParams) -> float:
    shortfall = max(0.0, params.preferred_clearance_m - clearance_m)
    return float(gain_m2 - params.travel_weight * path_distance_m - params.clearance_weight * shortfall)


def _line_of_sight(grid: PlanningGrid, start: tuple[int, int], end: tuple[int, int]) -> bool:
    """True when the straight cell-centre line stays on FREE cells (no corner cutting)."""
    occ = grid.occupancy
    h, w = occ.shape
    sr, sc = start
    er, ec = end
    if not (0 <= er < h and 0 <= ec < w) or occ[er, ec] != FREE:
        return False
    if start == end:
        return True
    r, c = sr, sc
    dx = float(ec - sc)
    dy = float(er - sr)
    step_c = 1 if dx > 0 else (-1 if dx < 0 else 0)
    step_r = 1 if dy > 0 else (-1 if dy < 0 else 0)
    inf = float("inf")
    if dx != 0.0:
        next_x = c + 1 if dx > 0 else c
        tmax_x = (next_x - (c + 0.5)) / dx
        tdelta_x = 1.0 / abs(dx)
    else:
        tmax_x = inf
        tdelta_x = inf
    if dy != 0.0:
        next_y = r + 1 if dy > 0 else r
        tmax_y = (next_y - (r + 0.5)) / dy
        tdelta_y = 1.0 / abs(dy)
    else:
        tmax_y = inf
        tdelta_y = inf
    max_steps = 2 * (abs(er - sr) + abs(ec - sc)) + 4
    for _ in range(max_steps):
        if r == er and c == ec:
            return True
        if abs(tmax_x - tmax_y) <= 1e-12:
            if step_r == 0 or step_c == 0:
                return False
            nr, nc = r + step_r, c + step_c
            side_r, side_c = r + step_r, c
            side2_r, side2_c = r, c + step_c
            if not (0 <= side_r < h and 0 <= side_c < w and occ[side_r, side_c] == FREE):
                return False
            if not (0 <= side2_r < h and 0 <= side2_c < w and occ[side2_r, side2_c] == FREE):
                return False
            r, c = nr, nc
            tmax_x += tdelta_x
            tmax_y += tdelta_y
        elif tmax_x < tmax_y:
            c += step_c
            tmax_x += tdelta_x
        else:
            r += step_r
            tmax_y += tdelta_y
        if not (0 <= r < h and 0 <= c < w) or occ[r, c] != FREE:
            return False
    return False


def generate_viewpoints(
    cluster: FrontierCluster,
    grid: PlanningGrid,
    passable: np.ndarray,
    clearance: np.ndarray,
    distances: np.ndarray,
    params: PlannerParams,
    blacklist: tuple[tuple[float, float], ...] | list[tuple[float, float]] = (),
    gain_cache: dict[tuple[int, int], float] | None = None,
    free_labels: np.ndarray | None = None,
    component_label: int | None = None,
) -> list[Viewpoint]:
    """Generate safe, reachable, non-blacklisted viewpoints for one cluster."""
    if not cluster.cells:
        return []
    max_candidates = max(0, int(params.max_candidates))
    if max_candidates == 0:
        return []
    h, w = grid.occupancy.shape
    rows = [r for r, _ in cluster.cells]
    cols = [c for _, c in cluster.cells]
    margin = int(math.ceil(params.sensor_range_m / grid.resolution_m))
    r_lo = max(0, min(rows) - margin)
    r_hi = min(h - 1, max(rows) + margin)
    c_lo = max(0, min(cols) - margin)
    c_hi = min(w - 1, max(cols) + margin)
    step = max(1, int(round(params.candidate_lattice_m / grid.resolution_m)))
    r_start = ((r_lo + step - 1) // step) * step
    c_start = ((c_lo + step - 1) // step) * step
    origin_x, origin_y = grid.origin_xy
    res = grid.resolution_m
    bl = list(blacklist)
    candidates: list[tuple[float, int, int]] = []
    for r in range(r_start, r_hi + 1, step):
        y = origin_y + (r + 0.5) * res
        for c in range(c_start, c_hi + 1, step):
            if not passable[r, c]:
                continue
            d = float(distances[r, c])
            if not math.isfinite(d):
                continue
            x = origin_x + (c + 0.5) * res
            if any(math.hypot(x - bx, y - by) < params.blacklist_radius_m - _EPS for bx, by in bl):
                continue
            candidates.append((d, r, c))
    if not candidates:
        return []
    if free_labels is None:
        free_labels, _ = ndimage.label(grid.occupancy == FREE, structure=_FOUR_CONN)
        component_label = int(free_labels[candidates[0][1], candidates[0][2]])
    # A line of sight through FREE cells (with the corner rule) implies the two
    # endpoints are in the same 4-connected FREE component. Every reachable
    # candidate is in the robot's component, so cells in other components can
    # never be visible and are skipped.
    cells = [cell for cell in cluster.cells if int(free_labels[cell]) == int(component_label)]
    if not cells:
        return []
    # TEST-0148: pre-filter the lattice by proximity to the frontier, not by
    # proximity to the robot. Sorting candidates by path distance (old
    # behaviour) filled the max_candidates cap with low-gain viewpoints near
    # the robot whenever the frontier was ~10 m away across mapped free floor
    # (diag27 at (5.75,22.07): north-west frontier 11 m away; the 64 closest
    # candidates all had gain <= 0.37 m2 < 0.5 threshold, so choose_goal
    # returned None and the mission declared FINISHED with 33.6 m2 north-west
    # + 26.2 m2 west still unexplored, coverage 0.9446). Sorting by Euclidean
    # distance to the nearest cluster cell lets the cap consider viewpoints
    # near the frontier where information gain is actually high; path
    # distance still enters the score (-travel_weight * path_distance_m).
    cell_arr = np.asarray(cells, dtype=np.float64)
    ranked: list[tuple[float, float, int, int]] = []
    for d, r, c in candidates:
        d_front = float(
            np.sqrt(np.min((cell_arr[:, 0] - r) ** 2 + (cell_arr[:, 1] - c) ** 2))
        )
        ranked.append((d_front, d, r, c))
    ranked.sort(key=lambda item: (item[0], item[1], item[2], item[3]))
    candidates = [(d, r, c) for _, d, r, c in ranked]

    def _select(min_clearance_m: float) -> list[tuple[float, int, int]]:
        selected: list[tuple[float, int, int]] = []
        for d, r, c in candidates:
            if float(clearance[r, c]) + _EPS < float(min_clearance_m):
                continue
            ordered = sorted(cells, key=lambda cell: (cell[0] - r) ** 2 + (cell[1] - c) ** 2)
            if any(_line_of_sight(grid, (r, c), cell) for cell in ordered):
                selected.append((d, r, c))
                if len(selected) >= max_candidates:
                    break
        return selected

    # Prefer viewpoints with a clearance buffer so they stay passable while
    # the robot approaches and the map updates; fall back to the exact minimum
    # clearance in genuinely tight areas so reachability is preserved.
    buffer_m = max(0.0, float(params.viewpoint_clearance_buffer_m))
    raw = _select(params.min_clearance_m + buffer_m)
    if not raw:
        raw = _select(params.min_clearance_m)

    viewpoints: list[Viewpoint] = []
    for d, r, c in raw:
        x, y = grid.cell_to_world(r, c)
        if gain_cache is not None:
            key = (r, c)
            gain = gain_cache.get(key)
            if gain is None:
                gain = information_gain_m2(grid, r, c, params)
                gain_cache[key] = gain
        else:
            gain = information_gain_m2(grid, r, c, params)
        clr = float(clearance[r, c])
        score = score_viewpoint(gain, d, clr, params)
        yaw = math.atan2(cluster.centroid_xy[1] - y, cluster.centroid_xy[0] - x)
        viewpoints.append(
            Viewpoint(
                row=r,
                col=c,
                x=x,
                y=y,
                yaw=yaw,
                path_distance_m=d,
                clearance_m=clr,
                gain_m2=gain,
                score=score,
            )
        )
    viewpoints.sort(key=lambda v: (-v.score, v.row, v.col))
    return viewpoints


def choose_goal(
    grid: PlanningGrid,
    robot_xy: tuple[float, float],
    params: PlannerParams,
    blacklist: tuple[tuple[float, float], ...] | list[tuple[float, float]] = (),
    *,
    cleanup: bool = False,
    nearest_start_max_m: float = 0.0,
    ignored_frontier: np.ndarray | None = None,
) -> GoalDecision | None:
    """Return the highest-utility valid goal, or None when none exists.

    With ``nearest_start_max_m > 0``, if the robot's current cell is not
    passable (e.g. it was pushed slightly inside the safety margin by the
    Nav2 controller, or the new map shrank clearance where it stopped), plan
    from the nearest passable cell within that distance instead of returning
    no plan forever.
    """
    clearance = compute_clearance(grid)
    passable = passable_mask(grid, clearance, params.min_clearance_m)
    start_xy = (float(robot_xy[0]), float(robot_xy[1]))
    sr, sc = grid.world_to_cell(start_xy[0], start_xy[1])
    h, w = passable.shape
    start_passable = 0 <= sr < h and 0 <= sc < w and bool(passable[sr, sc])
    if not start_passable and nearest_start_max_m > 0.0:
        cells = np.argwhere(passable)
        if cells.size == 0:
            return None
        xs = grid.origin_xy[0] + (cells[:, 1] + 0.5) * grid.resolution_m
        ys = grid.origin_xy[1] + (cells[:, 0] + 0.5) * grid.resolution_m
        d = np.hypot(xs - start_xy[0], ys - start_xy[1])
        k = int(np.argmin(d))
        if float(d[k]) > float(nearest_start_max_m) + _EPS:
            return None
        start_xy = (float(xs[k]), float(ys[k]))
        sr, sc = int(cells[k, 0]), int(cells[k, 1])
    distances = shortest_paths(grid, passable, start_xy)
    min_cells = min_cluster_cells(params, cleanup)
    min_gain = gain_threshold(params, cleanup)
    best: GoalDecision | None = None
    best_key: tuple[float, int, int, int] | None = None
    gain_cache: dict[tuple[int, int], float] = {}
    free_labels, _ = ndimage.label(grid.occupancy == FREE, structure=_FOUR_CONN)
    component_label = int(free_labels[sr, sc]) if (0 <= sr < h and 0 <= sc < w) else 0
    for cluster in detect_frontiers(grid, ignored_frontier):
        if len(cluster.cells) < min_cells:
            continue
        viewpoints = generate_viewpoints(
            cluster, grid, passable, clearance, distances, params, blacklist, gain_cache,
            free_labels=free_labels, component_label=component_label,
        )
        for vp in viewpoints:
            if vp.gain_m2 + _EPS < min_gain:
                continue
            key = (-vp.score, cluster.id, vp.row, vp.col)
            if best_key is None or key < best_key:
                best_key = key
                best = GoalDecision(viewpoint=vp, cluster=cluster, cleanup=cleanup)
    if best is not None:
        best = GoalDecision(
            viewpoint=best.viewpoint,
            cluster=best.cluster,
            cleanup=best.cleanup,
            cluster_world_cells=tuple(
                grid.cell_to_world(r, c) for r, c in best.cluster.cells
            ),
        )
    return best

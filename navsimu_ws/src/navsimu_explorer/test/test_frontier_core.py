import math

import numpy as np
import pytest

from navsimu_explorer.frontier_core import (
    PlannerParams,
    PlanningGrid,
    choose_goal,
    clip_planning_grid_to_bounds,
    compute_clearance,
    detect_frontiers,
    gain_threshold,
    generate_viewpoints,
    information_gain_m2,
    min_cluster_cells,
    passable_mask,
    score_viewpoint,
    seal_unknown_near_obstacles,
    shortest_paths,
)
from navsimu_explorer.mapper_core import (
    FREE,
    OCCUPIED,
    UNKNOWN,
    WarehouseBounds,
    coarsen_occupancy,
)


def test_clip_planning_grid_to_bounds_removes_exterior_frontiers():
    raw = _open_room()
    assert detect_frontiers(raw)  # all four unknown edges are frontiers without a boundary
    # Free cell centres span exactly 0.55..2.55 m; clamping to the warehouse
    # envelope makes the unknown exterior blocked, not unexplored interior.
    bounds = WarehouseBounds(0.55, 2.55, 0.55, 2.55)
    clipped = clip_planning_grid_to_bounds(raw, bounds)
    assert detect_frontiers(clipped) == []
    assert information_gain_m2(clipped, 15, 15, PlannerParams()) == 0.0
    assert choose_goal(clipped, (1.55, 1.55), PlannerParams()) is None
    assert detect_frontiers(raw)  # original planning grid is not mutated


def _open_room():
    occ = np.full((31, 31), UNKNOWN, dtype=np.int8)
    occ[5:26, 5:26] = FREE  # 2.1 m x 2.1 m known free room
    return PlanningGrid(occ, 0.1, (0.0, 0.0))


def test_open_room_finds_goal():
    goal = choose_goal(_open_room(), (1.55, 1.55), PlannerParams())
    assert goal is not None and goal.cleanup is False
    assert goal.viewpoint.gain_m2 >= 0.5
    assert math.isfinite(goal.viewpoint.path_distance_m)
    assert goal.viewpoint.clearance_m >= PlannerParams().min_clearance_m


def test_ignored_frontier_cells_retire_cluster():
    grid, params = _open_room(), PlannerParams()
    first = choose_goal(grid, (1.55, 1.55), params)
    assert first is not None
    assert len(first.cluster_world_cells) == len(first.cluster.cells)
    assert first.cluster_world_cells[0] == grid.cell_to_world(*first.cluster.cells[0])
    ignored = np.zeros(grid.occupancy.shape, dtype=bool)
    for r, c in first.cluster.cells:
        ignored[r, c] = True
    assert detect_frontiers(grid, ignored) == []
    assert choose_goal(grid, (1.55, 1.55), params, ignored_frontier=ignored) is None
    with pytest.raises(ValueError):
        detect_frontiers(grid, np.zeros((2, 2), dtype=bool))


def test_closed_known_room_has_no_goal_in_either_phase():
    grid = PlanningGrid(np.full((11, 11), FREE, dtype=np.int8), 0.1, (0.0, 0.0))
    assert detect_frontiers(grid) == []
    assert choose_goal(grid, (0.55, 0.55), PlannerParams(), cleanup=False) is None
    assert choose_goal(grid, (0.55, 0.55), PlannerParams(), cleanup=True) is None


def test_unreachable_frontier_is_ignored():
    occ = np.full((12, 20), OCCUPIED, dtype=np.int8)
    occ[2:9, 2:8] = FREE  # robot room, fully enclosed by occupied cells
    occ[2:9, 10:17] = FREE  # second room, separated by occupied cols 8-9
    occ[2:9, 17] = UNKNOWN  # frontier adjacent to the second room
    grid = PlanningGrid(occ, 0.1, (0.0, 0.0))
    p = PlannerParams(
        robot_radius_m=0.2, safety_margin_m=0.1, preferred_clearance_m=0.5, sensor_range_m=3.0
    )
    assert len(detect_frontiers(grid)) >= 1
    assert choose_goal(grid, (0.45, 0.55), p) is None


def test_score_prefers_near_over_far_with_same_gain():
    p = PlannerParams()
    assert score_viewpoint(10.0, 5.0, 0.8, p) == pytest.approx(9.0)
    assert score_viewpoint(10.0, 10.0, 0.8, p) == pytest.approx(8.0)
    assert score_viewpoint(10.0, 5.0, 0.3, p) < score_viewpoint(10.0, 5.0, 0.8, p)


def test_gain_counts_unknown_cells_once():
    grid = PlanningGrid(np.full((21, 21), UNKNOWN, dtype=np.int8), 0.1, (0.0, 0.0))
    grid.occupancy[10, 10] = FREE
    grid.occupancy[6:15, 6] = OCCUPIED
    grid.occupancy[6:15, 14] = OCCUPIED
    grid.occupancy[6, 6:15] = OCCUPIED
    grid.occupancy[14, 6:15] = OCCUPIED
    assert information_gain_m2(grid, 10, 10, PlannerParams(sensor_range_m=5.0)) == pytest.approx(0.48)


def test_diagonal_step_cannot_cut_blocked_corners():
    occ = np.array([[FREE, OCCUPIED], [OCCUPIED, FREE]], dtype=np.int8)
    grid = PlanningGrid(occ, 0.1, (0.0, 0.0))
    d = shortest_paths(grid, occ == FREE, (0.05, 0.05))
    assert math.isinf(d[1, 1])


def test_shortest_path_returns_metres_and_uses_diagonals():
    occ = np.full((5, 5), FREE, dtype=np.int8)
    grid = PlanningGrid(occ, 0.1, (0.0, 0.0))
    d = shortest_paths(grid, occ == FREE, (0.05, 0.05))
    assert d[0, 0] == pytest.approx(0.0)
    assert d[0, 1] == pytest.approx(0.1)
    assert d[1, 1] == pytest.approx(math.sqrt(2) * 0.1)
    assert math.isinf(shortest_paths(grid, occ == FREE, (-1.0, -1.0))[1, 1])


def test_blacklist_removes_viewpoint():
    grid, params = _open_room(), PlannerParams()
    first = choose_goal(grid, (1.55, 1.55), params)
    assert first is not None
    clearance = compute_clearance(grid)
    passable = passable_mask(grid, clearance, params.min_clearance_m)
    dist = shortest_paths(grid, passable, (1.55, 1.55))
    remaining = generate_viewpoints(
        first.cluster, grid, passable, clearance, dist, params, [(first.viewpoint.x, first.viewpoint.y)]
    )
    assert all(
        math.hypot(v.x - first.viewpoint.x, v.y - first.viewpoint.y)
        >= params.blacklist_radius_m - 1e-9
        for v in remaining
    )


def test_cluster_retirement_keeps_nearby_interior_goal():
    # A free room with an unknown interior island has two separate frontier
    # clusters (outer boundary and island ring) within 12 m of each other.
    occ = np.full((50, 50), UNKNOWN, dtype=np.int8)
    occ[5:45, 5:45] = FREE
    occ[20:30, 20:30] = UNKNOWN
    grid = PlanningGrid(occ, 0.1, (0.0, 0.0))
    params = PlannerParams()
    clusters = detect_frontiers(grid)
    assert len(clusters) >= 2
    first = choose_goal(grid, (1.25, 1.25), params)
    assert first is not None
    ignored = np.zeros(grid.occupancy.shape, dtype=bool)
    for r, c in first.cluster.cells:
        ignored[r, c] = True
    second = choose_goal(
        grid,
        (1.25, 1.25),
        params,
        [(first.viewpoint.x, first.viewpoint.y)],
        ignored_frontier=ignored,
    )
    assert second is not None
    assert (second.viewpoint.row, second.viewpoint.col) != (
        first.viewpoint.row, first.viewpoint.col
    )
    assert math.hypot(
        second.viewpoint.x - first.viewpoint.x,
        second.viewpoint.y - first.viewpoint.y,
    ) < 12.0


def test_cleanup_is_bounded_safety_net_not_low_gain_mop_up():
    p = PlannerParams()
    assert gain_threshold(p, cleanup=False) == 0.5
    assert gain_threshold(p, cleanup=True) == 1.5
    assert min_cluster_cells(p, cleanup=False) == 3
    assert min_cluster_cells(p, cleanup=True) == 3


def test_build_planning_grid_conservative_and_origin():
    from navsimu_explorer.frontier_core import build_planning_grid

    fine = np.full((6, 6), FREE, dtype=np.int8)
    fine[0, 0] = UNKNOWN
    fine[3, 3] = OCCUPIED
    pg = build_planning_grid(fine, (1.0, 2.0), 0.05, factor=2)
    assert pg.resolution_m == pytest.approx(0.1)
    assert pg.origin_xy == (1.0, 2.0)
    expected = coarsen_occupancy(fine, 2)
    np.testing.assert_array_equal(pg.occupancy, expected)
    assert pg.world_to_cell(1.0, 2.0) == (0, 0)
    assert pg.cell_to_world(0, 0) == pytest.approx((1.05, 2.05))


def test_choose_goal_can_escape_from_nearby_passable_start():
    grid, p = _open_room(), PlannerParams()
    # One cell inside the room edge (clearance 0.2 m < 0.6 m min clearance).
    assert choose_goal(grid, (0.65, 1.55), p) is None
    assert choose_goal(grid, (0.65, 1.55), p, nearest_start_max_m=0.1) is None
    goal = choose_goal(grid, (0.65, 1.55), p, nearest_start_max_m=1.0)
    assert goal is not None
    assert goal.viewpoint.clearance_m >= p.min_clearance_m


def test_viewpoint_clearance_buffer_preferred_with_tight_fallback():
    # Open room: chosen viewpoint should satisfy min clearance + buffer when
    # such a viewpoint exists (avoids marginal viewpoints becoming invalid as
    # the map updates while driving).
    grid, params = _open_room(), PlannerParams()
    goal = choose_goal(grid, (1.55, 1.55), params)
    assert goal is not None
    assert goal.viewpoint.clearance_m + 1e-9 >= (
        params.min_clearance_m + params.viewpoint_clearance_buffer_m
    )

    # If no viewpoint can satisfy the buffer, the planner must fall back to the
    # exact minimum clearance threshold instead of giving up reachability.
    impossible_buffer = PlannerParams(viewpoint_clearance_buffer_m=5.0)
    fallback = choose_goal(grid, (1.55, 1.55), impossible_buffer)
    assert fallback is not None
    assert fallback.viewpoint.clearance_m + 1e-9 >= impossible_buffer.min_clearance_m



def test_seal_unknown_near_obstacles_removes_halo_and_speckle_frontiers():
    # 4.1 m x 4.1 m free space with a 2 m vertical wall at col 20
    # (x = 2.05), a 2-cell UNKNOWN halo east of the wall, an isolated 1-cell
    # UNKNOWN speckle, and a genuine 12-cell UNKNOWN island.
    occ = np.full((41, 41), FREE, dtype=np.int8)
    occ[10:30, 20] = OCCUPIED
    occ[8:32, 21:23] = UNKNOWN
    occ[35, 5] = UNKNOWN  # isolated 1-cell speckle, far from the island
    occ[5:8, 5:9] = UNKNOWN
    grid = PlanningGrid(occ, 0.1, (0.0, 0.0))
    assert detect_frontiers(grid)

    sealed = seal_unknown_near_obstacles(
        grid, halo_radius_m=0.30, min_unknown_component_cells=5
    )
    # Halo cells within 0.30 m of the wall become occupied; terrain 0.4 m away
    # stays free and no longer borders unknown.
    assert np.all(sealed.occupancy[8:32, 21:23] == OCCUPIED)
    assert np.all(sealed.occupancy[8:32, 23:25] == FREE)
    # Isolated speckle is removed; the larger unknown island survives.
    assert sealed.occupancy[35, 5] == OCCUPIED
    assert np.all(sealed.occupancy[5:8, 5:9] == UNKNOWN)
    # FREE mask (clearance/passability) and original grid are unchanged.
    np.testing.assert_array_equal(grid.occupancy == FREE, sealed.occupancy == FREE)
    assert grid.occupancy[35, 5] == UNKNOWN and grid.occupancy[20, 21] == UNKNOWN
    # Only the genuine island still produces frontier cells near it; the wall
    # does not.
    frontier = detect_frontiers(sealed)
    cells = {cell for cluster in frontier for cell in cluster.cells}
    assert cells, "genuine unknown island should remain a frontier"
    assert all(not (10 <= r < 30 and 22 <= c <= 25) for r, c in cells)


def test_seal_unknown_near_obstacles_preserves_open_room_goal():
    grid = _open_room()
    sealed = seal_unknown_near_obstacles(
        grid, halo_radius_m=0.30, min_unknown_component_cells=5
    )
    goal = choose_goal(sealed, (1.55, 1.55), PlannerParams())
    assert goal is not None and goal.viewpoint.gain_m2 >= 0.5


def test_viewpoint_prefilter_prefers_frontier_near_candidates_over_robot_near():
    # Long 1.3 m wide corridor (rows 4..16 free, occupied walls) with an
    # unknown block beyond the far right end (cols 251..259). Robot is at the
    # left end; sensor range 3 m so robot-near candidates see zero unknown,
    # while a viewpoint near the right frontier has high gain. With
    # max_candidates=1 the old path-distance prefilter picked a robot-near
    # candidate with ~0 gain; the TEST-0148 frontier-distance ranking must
    # pick the viewpoint near the frontier instead.
    occ = np.full((21, 260), OCCUPIED, dtype=np.int8)
    occ[4:17, 4:251] = FREE
    occ[4:17, 251:260] = UNKNOWN
    grid = PlanningGrid(occ, 0.1, (0.0, 0.0))
    p = PlannerParams(
        sensor_range_m=3.0,
        max_candidates=1,
        preferred_clearance_m=0.5,
        viewpoint_clearance_buffer_m=0.0,
    )
    goal = choose_goal(grid, (1.05, 1.05), p)
    assert goal is not None and not goal.cleanup
    assert goal.viewpoint.x > 20.0
    assert goal.viewpoint.gain_m2 > 0.2
    assert math.isfinite(goal.viewpoint.path_distance_m)

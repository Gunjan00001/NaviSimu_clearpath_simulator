import math

import numpy as np
import pytest

from navsimu_explorer.mapper_core import (
    FREE,
    OCCUPIED,
    UNKNOWN,
    CorrectionTracker,
    LogOddsGrid,
    MapperParams,
    WarehouseBounds,
    clip_occupancy_to_bounds,
    coarsen_occupancy,
    correction_exceeds,
    known_area_within_bounds,
    stabilized_map_to_scan,
)


def test_integrate_scan_marks_free_and_occupied():
    g = LogOddsGrid(MapperParams(), (0.0, 0.0), (50, 50))
    g.integrate_scan((1.275, 1.275), 0.0, [1.0], 0.0, 0.0, 0.05, 5.0)
    occ = g.occupancy()
    assert occ[25, 25] == FREE and occ[25, 30] == FREE
    assert occ[25, 45] == OCCUPIED and occ[25, 46] == UNKNOWN


def test_integrate_scan_rotates_beam_by_robot_yaw():
    g = LogOddsGrid(MapperParams(), (0.0, 0.0), (50, 50))
    # Beam at 0 rad in the sensor frame, robot facing +y: endpoint is +y.
    g.integrate_scan((1.275, 1.275), math.pi / 2.0, [1.0], 0.0, 0.0, 0.05, 5.0)
    occ = g.occupancy()
    assert occ[45, 25] == OCCUPIED
    assert occ[25, 45] == UNKNOWN


def test_free_space_margin_stops_short_of_endpoint():
    g = LogOddsGrid(MapperParams(), (0.0, 0.0), (50, 50))
    # 1.0 m beam along +x: endpoint at col 45; TEST-0140 margin 0.15 m keeps
    # the three cells before the endpoint (cols 42, 43, 44) from being cleared.
    g.integrate_scan((1.275, 1.275), 0.0, [1.0], 0.0, 0.0, 0.05, 5.0)
    occ = g.occupancy()
    assert occ[25, 25] == FREE and occ[25, 41] == FREE
    assert occ[25, 42] == UNKNOWN and occ[25, 43] == UNKNOWN and occ[25, 44] == UNKNOWN
    assert occ[25, 45] == OCCUPIED


def test_two_hits_needed_for_occupied_and_one_for_free():
    g = LogOddsGrid(MapperParams(), (0.0, 0.0), (50, 50))
    # endpoint at 2.275 is col 45; first hit gets +0.85 which clears 0.70 already
    g.integrate_scan((1.275, 1.275), 0.0, [1.0], 0.0, 0.0, 0.05, 5.0)
    assert g.occupancy()[25, 45] == OCCUPIED
    # A beam just short leaves the previous endpoint uncertain but not erased.
    g2 = LogOddsGrid(MapperParams(), (0.0, 0.0), (50, 50))
    g2.log_odds[10, 10] += 0.30  # below 0.70
    g2.log_odds[10, 11] += -0.20  # above free threshold -0.40
    occ = g2.occupancy()
    assert occ[10, 10] == UNKNOWN and occ[10, 11] == UNKNOWN


def test_out_of_range_beam_clears_only_within_range():
    g = LogOddsGrid(MapperParams(), (0.0, 0.0), (5, 200))
    g.integrate_scan((0.025, 0.025), 0.0, [20.0], 0.0, 0.0, 0.05, 5.0)
    occ = g.occupancy()
    assert occ[0, 50] == FREE and occ[0, 150] == UNKNOWN
    assert not np.any(occ == OCCUPIED)


def test_beam_below_range_min_is_ignored():
    g = LogOddsGrid(MapperParams(), (0.0, 0.0), (20, 20))
    before = g.log_odds.copy()
    g.integrate_scan((0.525, 0.525), 0.0, [0.01, float("nan")], 0.0, 0.0, 0.05, 5.0)
    np.testing.assert_array_equal(g.log_odds, before)


def test_warehouse_bounds_validation_and_contains():
    b = WarehouseBounds(-15.1, 15.1, -25.0, 25.2)
    assert b.width_m == pytest.approx(30.2)
    assert b.height_m == pytest.approx(50.2)
    assert b.contains(0.0, 0.0)
    assert b.contains(-15.1, -25.0) and b.contains(15.1, 25.2)
    assert not b.contains(15.11, 0.0) and not b.contains(0.0, -25.01)
    assert b.contains(0.0, 0.0, inset_m=0.5)  # inside even with 0.5 m inset
    with pytest.raises(ValueError):
        WarehouseBounds(1.0, 1.0, 0.0, 2.0)
    with pytest.raises(ValueError):
        WarehouseBounds(float("nan"), 1.0, 0.0, 2.0)


def test_clip_occupancy_to_bounds_marks_outside_occupied():
    occ = np.full((10, 10), UNKNOWN, dtype=np.int8)
    occ[2:8, 2:8] = FREE
    occ[5, 5] = UNKNOWN
    original = occ.copy()
    b = WarehouseBounds(0.25, 0.75, 0.25, 0.75)  # cell centres 0.25..0.75 inclusive
    out = clip_occupancy_to_bounds(occ, (0.0, 0.0), 0.1, b)
    assert out[2, 2] == FREE and out[7, 7] == FREE
    assert out[5, 5] == UNKNOWN  # interior observations are untouched
    assert out[0, 0] == OCCUPIED and out[1, 5] == OCCUPIED
    assert out[8, 8] == OCCUPIED and out[9, 9] == OCCUPIED
    np.testing.assert_array_equal(occ, original)  # input not mutated


def test_known_area_within_bounds_ignores_clipped_exterior():
    occ = np.full((10, 10), UNKNOWN, dtype=np.int8)
    occ[2:8, 2:8] = FREE
    occ[5, 5] = OCCUPIED
    b = WarehouseBounds(0.25, 0.75, 0.25, 0.75)
    clipped = clip_occupancy_to_bounds(occ, (0.0, 0.0), 0.1, b)
    # 6x6 inside cells are known (35 free + 1 occupied); artificial exterior
    # occupied cells must not inflate goal-progress or known-area accounting.
    assert known_area_within_bounds(clipped, (0.0, 0.0), 0.1, b) == pytest.approx(0.36)
    assert known_area_within_bounds(occ, (0.0, 0.0), 0.1, b) == pytest.approx(0.36)


def test_coarsen_conservative():
    fine = np.array(
        [
            [FREE, FREE, FREE, UNKNOWN],
            [FREE, FREE, FREE, UNKNOWN],
            [OCCUPIED, FREE, UNKNOWN, UNKNOWN],
            [FREE, FREE, UNKNOWN, UNKNOWN],
        ],
        dtype=np.int8,
    )
    np.testing.assert_array_equal(
        coarsen_occupancy(fine, 2),
        np.array([[FREE, UNKNOWN], [OCCUPIED, UNKNOWN]], dtype=np.int8),
    )


def test_coarsen_pads_odd_dimensions_with_unknown():
    fine = np.full((3, 3), FREE, dtype=np.int8)
    out = coarsen_occupancy(fine, 2)
    assert out.shape == (2, 2)
    assert out[0, 0] == FREE
    assert out[1, 1] == UNKNOWN  # padded row/column makes that block mixed


def test_correction_threshold_is_inclusive():
    assert correction_exceeds(0.024, 0.0, 0.0) is False
    assert correction_exceeds(0.025, 0.0, 0.0) is True
    assert correction_exceeds(0.0, 0.0, math.radians(0.49)) is False
    assert correction_exceeds(0.0, 0.0, math.radians(0.50)) is True


def test_correction_tracker_accumulates_and_shifts_once():
    t = CorrectionTracker()
    assert t.update((0.0, 0.0, 0.0)) is None
    assert t.update((0.02, 0.0, 0.0)) is None  # below half-cell threshold
    delta = t.update((0.03, 0.0, 0.0))  # accumulated 0.03 m
    assert delta == pytest.approx((0.03, 0.0, 0.0), abs=1e-9)
    assert t.update((0.03, 0.0, 0.0)) is None  # same transform does not shift twice


def test_correction_tracker_handles_yaw_and_translation():
    t = CorrectionTracker()
    assert t.update((0.0, 0.0, 0.0)) is None
    delta = t.update((0.0, 0.0, math.pi / 2.0))
    assert delta is not None
    assert delta == pytest.approx((0.0, 0.0, math.pi / 2.0), abs=1e-9)


def test_correction_tracker_composes_nonzero_baseline():
    # A 90 degree change of map->odom yaw around the map origin while its
    # translation stays (1, 2) moves points by current * inverse(applied).
    t = CorrectionTracker()
    assert t.update((1.0, 2.0, 0.0)) is None
    delta = t.update((1.0, 2.0, math.pi / 2.0))
    assert delta == pytest.approx((3.0, 1.0, math.pi / 2.0), abs=1e-9)


def test_apply_correction_translates_grid():
    g = LogOddsGrid(MapperParams(), (0.0, 0.0), (50, 50))
    g.integrate_scan((1.275, 0.525), 0.0, [1.0], 0.0, 0.0, 0.05, 5.0)
    assert g.occupancy()[10, 45] == OCCUPIED
    g.apply_correction(0.20, 0.05, 0.0)
    assert g.occupancy()[11, 49] == OCCUPIED
    assert g.occupancy()[10, 45] != OCCUPIED


def test_correction_tracker_large_threshold_ignores_small_shifts():
    t = CorrectionTracker(translation_threshold_m=0.10, yaw_threshold_rad=math.radians(1.0))
    assert t.update((0.0, 0.0, 0.0)) is None
    assert t.update((0.05, 0.0, 0.0)) is None
    assert t.update((0.09, 0.0, 0.0)) is None
    delta = t.update((0.10, 0.0, 0.0))
    assert delta == pytest.approx((0.10, 0.0, 0.0), abs=1e-9)
    assert t.update((0.10, 0.0, 0.0)) is None
    assert t.update((0.10, 0.0, math.radians(0.9))) is None
    delta = t.update((0.10, 0.0, math.radians(1.0)))
    assert delta is not None
    assert delta[2] == pytest.approx(math.radians(1.0), abs=1e-9)
    assert math.hypot(delta[0], delta[1]) < 0.002  # baseline offset rotated by 1 deg


def test_apply_correction_keeps_thin_obstacle_line_occupied():
    g = LogOddsGrid(MapperParams(), (0.0, 0.0), (60, 60))
    g.log_odds[10:50, 40] = 4.0  # one-cell-thick occupied line
    g.apply_correction(0.10, 0.0, 0.0)  # +2 columns, nearest-neighbour resample
    occ = g.occupancy()
    assert np.all(occ[10:50, 42] == OCCUPIED)
    assert not np.any(occ[10:50, 43] == OCCUPIED)
    # A stray free miss no longer erases a single hit under the TEST-0140 +1.20 weight.
    hit = MapperParams().log_odds_occupied_hit
    free = MapperParams().log_odds_free_hit
    assert hit + free > MapperParams().occupied_threshold


def test_zero_correction_leaves_grid_unchanged():
    g = LogOddsGrid(MapperParams(), (0.0, 0.0), (50, 50))
    g.integrate_scan((1.275, 0.575), 0.0, [1.0], 0.0, 0.0, 0.05, 5.0)
    before = g.occupancy().copy()
    g.apply_correction(0.0, 0.0, 0.0)
    np.testing.assert_array_equal(g.occupancy(), before)


def test_grow_preserves_cells_and_origin():
    g = LogOddsGrid(MapperParams(), (0.0, 0.0), (20, 20))
    g.integrate_scan((0.275, 0.275), 0.0, [0.5], 0.0, 0.0, 0.05, 5.0)
    old_origin = g.origin_xy
    before = g.occupancy().copy()
    assert np.any(before == OCCUPIED)
    g.ensure_world_bounds((-1.0, -1.0), (2.0, 2.0))
    assert g.origin_xy[0] <= -1.0 and g.origin_xy[1] <= -1.0
    for r, c in zip(*np.where(before == OCCUPIED)):
        x = old_origin[0] + (c + 0.5) * 0.05
        y = old_origin[1] + (r + 0.5) * 0.05
        nr, nc = g.world_to_cell(x, y)
        assert g.occupancy()[nr, nc] == OCCUPIED


def test_stabilized_map_to_scan_ignores_jitter_but_follows_world():
    # Grid drawn at applied map->odom; live map->odom shifted by +0.12 m x.
    applied = (0.0, 0.0, 0.0)
    current = (0.12, 0.0, 0.0)
    # Robot at base (1.0, 2.0) yaw 0.5 in the live map frame:
    # odom->scan = inv(current) o map->scan, so map->scan = current o odom->scan.
    odom_scan = (1.0, 2.0, 0.5)
    c, s = math.cos(current[2]), math.sin(current[2])
    map_scan = (
        current[0] + c * odom_scan[0] - s * odom_scan[1],
        current[1] + s * odom_scan[0] + c * odom_scan[1],
        odom_scan[2],
    )
    used = stabilized_map_to_scan(applied, current, map_scan)
    # Scan lands at the applied-frame pose (odom->scan), not shifted by the
    # +0.12 m map->odom jitter.
    assert used == pytest.approx(odom_scan, abs=1e-9)
    # With applied == current the result is the raw map->scan transform.
    same = stabilized_map_to_scan(current, current, map_scan)
    assert same == pytest.approx(map_scan, abs=1e-9)

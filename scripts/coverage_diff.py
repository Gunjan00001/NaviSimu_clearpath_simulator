#!/usr/bin/env python3
"""Offline coverage-difference diagnostic for one NaviSimu run directory."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
for p in (
    REPO_ROOT / "navsimu_ws" / "src" / "navsimu_eval",
    REPO_ROOT / "navsimu_ws" / "src" / "navsimu_explorer",
):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from navsimu_eval.metrics import (  # noqa: E402
    coverage_fraction,
    load_occupancy_map,
    missed_reachable_components,
    reachable_free_mask,
)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("run_dir")
    ap.add_argument("--reference", default=str(REPO_ROOT / "navsimu_ws/src/navsimu_eval/reference/warehouse.yaml"))
    ap.add_argument("--robot-radius", type=float, required=True)
    ap.add_argument("--out", default=None)
    args = ap.parse_args(argv)
    run_dir = Path(args.run_dir)
    ref = load_occupancy_map(args.reference)
    final = load_occupancy_map(str(run_dir / "map.yaml"))
    mask = reachable_free_mask(ref, (0.0, 0.0), args.robot_radius)
    comps = missed_reachable_components(final, ref, mask)
    coverage = coverage_fraction(final, ref, mask)
    missed_cells = int(sum(c["cells"] for c in comps))
    result = {
        "run_dir": str(run_dir.resolve()),
        "reference": str(Path(args.reference).resolve()),
        "robot_radius_m": float(args.robot_radius),
        "reachable_cells": int(np.count_nonzero(mask)),
        "covered_fraction": coverage,
        "missed_cells": missed_cells,
        "missed_area_m2": float(missed_cells * ref.resolution_m * ref.resolution_m),
        "components": comps,
    }
    if args.out:
        out = Path(args.out)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(
        f"coverage={coverage:.4f} reachable={result['reachable_cells']} "
        f"missed_cells={missed_cells} missed_area={result['missed_area_m2']:.2f} m2 components={len(comps)}"
    )
    for i, c in enumerate(comps[:12]):
        b = c["bbox"]
        print(
            f"  {i}: area={c['area_m2']:.2f} m2 cells={c['cells']} "
            f"bbox=[{b['x_min']:.2f},{b['x_max']:.2f}]x[{b['y_min']:.2f},{b['y_max']:.2f}] "
            f"centroid=({c['centroid_xy'][0]:.2f},{c['centroid_xy'][1]:.2f})"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

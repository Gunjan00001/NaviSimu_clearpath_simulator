"""Offline evaluator CLI: ``ros2 run navsimu_eval evaluate RUN_DIR --reference ...``."""

from __future__ import annotations

import argparse
import json
import os
import sys

from .metrics import evaluate_run


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Evaluate one NaviSimu warehouse run against reference truth.")
    parser.add_argument("run_dir", help="Run directory containing summary.json, map.yaml, etc.")
    parser.add_argument("--reference", required=True, help="Reference occupancy map YAML aligned to the start frame.")
    parser.add_argument("--robot-radius", required=True, type=float, help="Robot footprint radius in metres.")
    parser.add_argument("--min-coverage", type=float, default=0.95, help="Minimum reachable-free coverage (default 0.95).")
    parser.add_argument("--max-ate-rmse", type=float, default=0.25, help="Maximum ATE RMSE in metres (default 0.25).")
    parser.add_argument("--quiet", action="store_true", help="Do not print the gate table.")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = _build_parser().parse_args(argv)
    report = evaluate_run(
        args.run_dir,
        args.reference,
        robot_radius_m=args.robot_radius,
        min_coverage=args.min_coverage,
        max_ate_rmse_m=args.max_ate_rmse,
    )
    os.makedirs(args.run_dir, exist_ok=True)
    report_path = os.path.join(args.run_dir, "report.json")
    tmp_path = report_path + ".tmp"
    with open(tmp_path, "w", encoding="utf-8", newline="\n") as fh:
        json.dump(report, fh, indent=2, sort_keys=True)
        fh.write("\n")
    os.replace(tmp_path, report_path)
    if not args.quiet:
        for gate in report["gates"]:
            word = "PASS" if gate["passed"] else "FAIL"
            line = f"{word} {gate['name']} value={gate.get('value')} threshold={gate.get('threshold')}"
            if gate.get("error"):
                line += f" error={gate['error']}"
            print(line)
        m = report["metrics"]
        print(
            f"RESULT {'PASS' if report['passed'] else 'FAIL'} "
            f"coverage={m.get('coverage')} ate_rmse_m={m.get('ate_rmse_m')} collisions={m.get('collisions')}"
        )
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())

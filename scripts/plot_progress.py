#!/usr/bin/env python3
"""Generate the README progress SVGs from docs/progress/*.csv (stdlib only)."""

from __future__ import annotations

import csv
from html import escape
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "docs" / "progress"

BG = "#ffffff"
INK = "#1f2937"
MUTED = "#6b7280"
GRID = "#e5e7eb"
COLORS = {"20": "#2563eb", "21": "#dc2626", "22a": "#16a34a", "22b": "#7c3aed", "23": "#0f766e"}
FONT = "Segoe UI, Arial, sans-serif"


def _svg(width: int, height: int, body: list[str]) -> str:
    return (
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" '
        f'viewBox="0 0 {width} {height}" role="img">\n'
        f'<rect width="{width}" height="{height}" rx="14" fill="{BG}"/>\n'
        + "\n".join(body)
        + "\n</svg>\n"
    )


def _text(x: float, y: float, value: str, size: int = 13, fill: str = INK,
          anchor: str = "middle", weight: str = "normal", transform: str = "") -> str:
    extra = f' transform="{transform}"' if transform else ""
    return (
        f'<text x="{x:.1f}" y="{y:.1f}" font-family="{FONT}" font-size="{size}" '
        f'fill="{fill}" text-anchor="{anchor}" font-weight="{weight}"{extra}>{escape(value)}</text>'
    )


def _bar_chart(path: Path, title: str, subtitle: str, rows: list[dict], field: str,
               y_max: float, y_ticks: list[float], target: float, target_label: str,
               value_fmt: str, y_label: str) -> None:
    width, height = 940, 400
    left, right, top, bottom = 70, 28, 72, 86
    plot_w, plot_h = width - left - right, height - top - bottom
    n = len(rows)
    slot = plot_w / n
    bar_w = slot * 0.62
    body = [
        _text(left, 30, title, 20, INK, "start", "700"),
        _text(left, 51, subtitle, 12.5, MUTED, "start"),
    ]
    for tick in y_ticks:
        y = top + plot_h * (1.0 - tick / y_max)
        body.append(f'<line x1="{left}" y1="{y:.1f}" x2="{width - right}" y2="{y:.1f}" stroke="{GRID}" stroke-width="1"/>')
        body.append(_text(left - 10, y + 4, f"{tick:g}", 12, MUTED, "end"))
    ty = top + plot_h * (1.0 - target / y_max)
    body.append(
        f'<line x1="{left}" y1="{ty:.1f}" x2="{width - right}" y2="{ty:.1f}" '
        f'stroke="#ea580c" stroke-width="2" stroke-dasharray="7 5"/>'
    )
    body.append(_text(width - right, ty - 7, target_label, 12, "#c2410c", "end", "600"))
    for idx, row in enumerate(rows):
        value = float(row[field])
        cx = left + slot * (idx + 0.5)
        x = cx - bar_w / 2
        bar_h = plot_h * max(0.0, min(1.0, value / y_max))
        y = top + plot_h - bar_h
        color = COLORS.get(row["attempt"], "#64748b")
        body.append(
            f'<rect x="{x:.1f}" y="{y:.1f}" width="{bar_w:.1f}" height="{bar_h:.1f}" '
            f'rx="4" fill="{color}"/>'
        )
        body.append(_text(cx, y - 7, value_fmt.format(value), 12.5, INK, "middle", "700"))
        label = f"A{row['attempt']} · s{row['seed']}"
        body.append(_text(cx, top + plot_h + 22, label, 12.5, INK))
        body.append(_text(cx, top + plot_h + 39, row["terminal"], 10.5, MUTED))
    body.append(
        f'<text x="18" y="{top + plot_h / 2:.1f}" font-family="{FONT}" font-size="12" '
        f'fill="{MUTED}" text-anchor="middle" transform="rotate(-90 18 {top + plot_h / 2:.1f})">'
        f'{escape(y_label)}</text>'
    )
    path.write_text(_svg(width, height, body), encoding="utf-8", newline="\n")


def _tests_chart(path: Path, rows: list[dict]) -> None:
    width, height = 940, 390
    left, right, top, bottom = 350, 45, 76, 48
    plot_w, plot_h = width - left - right, height - top - bottom
    counts = [int(r["tests"]) for r in rows]
    x_max = max(100, ((max(counts) + 49) // 40) * 40)  # headroom above max, ticks every 40
    ticks = list(range(0, x_max + 1, 40))
    body = [
        _text(70, 30, "Unit / config test suite growth", 20, INK, "start", "700"),
        _text(70, 51, "Local tests passing as the stack was built and hardened (not a substitute for live acceptance)", 12.5, MUTED, "start"),
    ]
    for tick in ticks:
        x = left + plot_w * tick / x_max
        body.append(f'<line x1="{x:.1f}" y1="{top - 6}" x2="{x:.1f}" y2="{top + plot_h}" stroke="{GRID}" stroke-width="1"/>')
        body.append(_text(x, top + plot_h + 22, str(tick), 12, MUTED))
    body.append(f'<line x1="{left}" y1="{top + plot_h}" x2="{left + plot_w}" y2="{top + plot_h}" stroke="#cbd5e1" stroke-width="1"/>')
    row_h = plot_h / len(rows)
    bar_h = min(20.0, row_h * 0.62)
    for idx, (row, value) in enumerate(zip(rows, counts)):
        cy = top + row_h * (idx + 0.5)
        y = cy - bar_h / 2
        bar_w = plot_w * value / x_max
        color = "#0f766e" if idx == len(rows) - 1 else "#2563eb"
        body.append(_text(left - 14, cy + 4, row["label"], 12, INK, "end", "500"))
        body.append(
            f'<rect x="{left}" y="{y:.1f}" width="{plot_w}" height="{bar_h:.1f}" rx="4" fill="#f3f4f6"/>'
        )
        body.append(
            f'<rect x="{left}" y="{y:.1f}" width="{bar_w:.1f}" height="{bar_h:.1f}" rx="4" fill="{color}"/>'
        )
        body.append(_text(left + bar_w + 8, cy + 4, str(value), 12.5, INK, "start", "700"))
    assert all(0 < c < x_max for c in counts)
    path.write_text(_svg(width, height, body), encoding="utf-8", newline="\n")


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    with open(OUT / "attempts.csv", newline="", encoding="utf-8") as fh:
        attempts = list(csv.DictReader(fh))
    with open(OUT / "tests.csv", newline="", encoding="utf-8") as fh:
        tests = list(csv.DictReader(fh))
    _bar_chart(
        OUT / "coverage.svg",
        "Coverage progress by acceptance run",
        "Higher is better. Only accepted/archived live attempts 20-23 are plotted; earlier aborted debug attempts are in failure.md.",
        attempts, "coverage_pct", 100.0, [0, 25, 50, 75, 100], 95.0, "target 95%", "{:.2f}%", "reference reachable free space covered",
    )
    _bar_chart(
        OUT / "ate.svg",
        "Localization ATE progress by acceptance run",
        "Lower is better. Attempt 22 exposed long-run false loop closures / map warping; attempt 23 passed all gates with the final pose-graph config.",
        attempts, "ate_rmse_m", 3.0, [0, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0], 0.25, "target <= 0.25 m", "{:.3f} m", "ATE RMSE vs ground truth (m)",
    )
    _tests_chart(OUT / "tests.svg", tests)
    print("wrote coverage.svg, ate.svg, tests.svg")


if __name__ == "__main__":
    main()

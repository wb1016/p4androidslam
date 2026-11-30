"""``p4slam-compare-calib``: verify independent sweeps describe one camera.

A calibration can fit its own data well and still be wrong. The invariant a
wrong object grid cannot fake is repeatability: the same camera mode must give
the same intrinsics from independent recordings. This tool compares the JSON
files written by ``p4-calib`` and fails when they disagree.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path


def corner_radius_ratio(data: dict, normalized_radius: float = 0.7) -> float:
    r2 = normalized_radius * normalized_radius
    return (
        1.0
        + data["k1"] * r2
        + data["k2"] * r2 * r2
        + data.get("k3", 0.0) * r2 * r2 * r2
    )


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="compare p4-calib JSON outputs from the same camera mode"
    )
    parser.add_argument("files", nargs="+", type=Path)
    parser.add_argument(
        "--max-fx-pct",
        type=float,
        default=1.5,
        help="allowed fx/fy spread, percent of mean",
    )
    parser.add_argument(
        "--max-c-ratio",
        type=float,
        default=0.02,
        help="allowed cx/cy spread as a fraction of the image",
    )
    parser.add_argument(
        "--max-radial-pct",
        type=float,
        default=0.5,
        help="allowed corner radial-correction spread, percent",
    )
    return parser


def main() -> int:
    args = build_parser().parse_args()
    rows = []
    for path in args.files:
        try:
            data = json.loads(path.read_text())
        except Exception as exc:
            print(f"{path.name}: cannot read ({exc})", file=sys.stderr)
            return 1
        data["_name"] = path.stem
        rows.append(data)
    if len(rows) < 2:
        print("need at least two calibrations to compare", file=sys.stderr)
        return 1

    width, height = rows[0]["width"], rows[0]["height"]
    for data in rows:
        if data["width"] != width or data["height"] != height:
            print(
                f"{data['_name']}: image size {data['width']}x"
                f"{data['height']} differs from {width}x{height} - not the "
                "same capture mode",
                file=sys.stderr,
            )
            return 1

    header = (
        f"{'sweep':<26}{'views':>6}{'fx':>9}{'fy':>9}{'cx':>8}{'cy':>8}"
        f"{'k1':>9}{'k2':>9}{'corner':>8}{'rms':>8}"
    )
    print(header)
    print("-" * len(header))
    for data in rows:
        print(
            f"{data['_name']:<26}{data.get('views', 0):>6}{data['fx']:>9.2f}"
            f"{data['fy']:>9.2f}{data['cx']:>8.2f}{data['cy']:>8.2f}"
            f"{data['k1']:>9.4f}{data['k2']:>9.4f}"
            f"{corner_radius_ratio(data):>8.4f}{data['rms_px']:>8.3f}"
        )

    def spread(key: str) -> float:
        values = [data[key] for data in rows]
        mean = sum(values) / len(values)
        return (max(values) - min(values)) / mean * 100.0 if mean else 0.0

    fx_pct = spread("fx")
    fy_pct = spread("fy")
    cx_px = max(data["cx"] for data in rows) - min(data["cx"] for data in rows)
    cy_px = max(data["cy"] for data in rows) - min(data["cy"] for data in rows)
    radial = [corner_radius_ratio(data) for data in rows]
    radial_pct = (max(radial) - min(radial)) / (sum(radial) / len(radial)) * 100.0
    print()
    print(
        f"spread: fx {fx_pct:.2f}%  fy {fy_pct:.2f}%  "
        f"cx {cx_px:.1f}px  cy {cy_px:.1f}px  "
        f"corner radial {radial_pct:.2f}%"
    )

    failures = []
    if fx_pct > args.max_fx_pct:
        failures.append(f"fx spread {fx_pct:.2f}% > {args.max_fx_pct}%")
    if fy_pct > args.max_fx_pct:
        failures.append(f"fy spread {fy_pct:.2f}% > {args.max_fx_pct}%")
    if cx_px > args.max_c_ratio * width:
        failures.append(f"cx spread {cx_px:.1f}px > {args.max_c_ratio * width:.1f}px")
    if cy_px > args.max_c_ratio * height:
        failures.append(f"cy spread {cy_px:.1f}px > {args.max_c_ratio * height:.1f}px")
    if radial_pct > args.max_radial_pct:
        failures.append(
            f"corner radial spread {radial_pct:.2f}% > {args.max_radial_pct}%"
        )
    if failures:
        for failure in failures:
            print(f"FAIL - {failure}", file=sys.stderr)
        print(
            "FAIL - the sweeps do not describe the same camera; do not "
            "ship these values",
            file=sys.stderr,
        )
        return 1
    print("OK - all sweeps agree on the same camera")
    return 0

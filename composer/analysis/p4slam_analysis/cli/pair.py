"""``p4slam-pair``: score a phone session against a recorder session.

The devices keep independent clocks, so pairing starts from the acoustic
start tie and then correlates the gyro magnitude on a common grid. A rigidly
co-mounted pair peaks near 1; two devices that merely sat on the same desk
land in a lower control range.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

from .. import session

DESK_CORR_MAX = 0.83


def _load_phone(path: Path):
    meta = session.load_meta(path / "phone" / "meta.json")
    imu = session.load_phone_imu(path / "phone" / "imu_raw.csv")
    mask = imu["gyro_mask"]
    return imu["ts_ntp_ns"][mask], np.linalg.norm(imu["gyro"][mask], axis=1), meta


def _load_p4(path: Path):
    # Accept either a recorder directory (files at the top) or a merged
    # session's p4/ subdirectory.
    base = path / "p4" if (path / "p4" / "meta.json").exists() else path
    meta = session.load_meta(base / "meta.json")
    imu_path = base / "imu_raw.bin"
    if not imu_path.exists():
        imu_path = base / "imu_raw.csv"
    imu = session.load_p4_imu(imu_path)
    return imu["ts_ns"], np.linalg.norm(imu["gyro"], axis=1), meta


def _unit(x: np.ndarray) -> np.ndarray:
    x = x - x.mean()
    norm = np.linalg.norm(x)
    return x / norm if norm > 0 else x


def score(
    phone_dir: Path,
    p4_dir: Path,
    *,
    grid_hz: float = 50.0,
    lag_s: float = 60.0,
    tie_tol_s: float = 1.0,
) -> dict:
    """Correlate gyro magnitude for one candidate pair."""
    phone_t, phone_g, phone_meta = _load_phone(phone_dir)
    p4_t, p4_g, p4_meta = _load_p4(p4_dir)

    s_emit = int(phone_meta.get("s_emit_utc_ns") or 0)
    s_onset = int(p4_meta.get("s_onset_ns") or 0)
    seed_ns = float(s_emit - s_onset) if s_emit and s_onset else None
    if seed_ns is None:
        return {
            "phone": phone_dir.name,
            "p4": p4_dir.name,
            "error": "no acoustic seed (s_emit_utc_ns / s_onset_ns)",
        }

    low = min(phone_t[0], p4_t[0] + seed_ns - lag_s * 1e9)
    high = max(phone_t[-1], p4_t[-1] + seed_ns + lag_s * 1e9)
    grid = np.arange(low, high, 1e9 / grid_hz)
    if grid.size < 16:
        return {"phone": phone_dir.name, "p4": p4_dir.name, "error": "too short"}

    phone_on_grid = np.interp(grid, phone_t.astype(np.float64), phone_g)
    p4_on_grid = np.interp(grid, (p4_t + seed_ns).astype(np.float64), p4_g)

    count = grid.size
    max_shift = int(round(lag_s * grid_hz))
    shifts = np.arange(-max_shift, max_shift + 1)
    span_phone = (grid >= phone_t[0]) & (grid <= phone_t[-1])
    span_p4 = (grid >= p4_t[0] + seed_ns) & (grid <= p4_t[-1] + seed_ns)
    minimum = int(4.0 * grid_hz)
    correlations = np.empty(shifts.size)
    covered = np.zeros(shifts.size, dtype=np.int64)
    for index, shift in enumerate(shifts):
        if shift >= 0:
            a, b = phone_on_grid[shift:], p4_on_grid[: count - shift]
            in_a, in_b = span_phone[shift:], span_p4[: count - shift]
        else:
            a, b = phone_on_grid[: count + shift], p4_on_grid[-shift:]
            in_a, in_b = span_phone[: count + shift], span_p4[-shift:]
        keep = np.isfinite(a) & np.isfinite(b) & in_a & in_b
        covered[index] = int(keep.sum())
        if covered[index] < minimum:
            correlations[index] = -np.inf
            continue
        correlations[index] = float(np.dot(_unit(a[keep]), _unit(b[keep])))

    best = int(np.argmax(correlations))
    if not np.isfinite(correlations[best]):
        return {
            "phone": phone_dir.name,
            "p4": p4_dir.name,
            "error": "no overlapping window",
        }
    lag = float(shifts[best]) / grid_hz
    tie_ok = abs(lag) <= tie_tol_s
    overlap_s = covered[best] / grid_hz
    shortest = min(float(phone_t[-1] - phone_t[0]), float(p4_t[-1] - p4_t[0])) / 1e9
    coverage = overlap_s / shortest if shortest > 0 else 0.0
    return {
        "phone": phone_dir.name,
        "p4": p4_dir.name,
        "corr": round(float(correlations[best]), 4),
        "lag_s": round(lag, 4),
        "seed_error_s": round(lag, 4),
        "overlap_s": round(overlap_s, 3),
        "coverage": round(coverage, 3),
        "tie_ok": bool(tie_ok),
        "phone_span_s": round(float(phone_t[-1] - phone_t[0]) / 1e9, 3),
        "p4_span_s": round(float(p4_t[-1] - p4_t[0]) / 1e9, 3),
        "rigid": bool(tie_ok and correlations[best] > DESK_CORR_MAX),
    }


def _phone_dirs(root: Path) -> list[Path]:
    return sorted(
        path
        for path in root.iterdir()
        if path.is_dir() and (path / "phone" / "meta.json").exists()
    )


def _p4_dirs(root: Path) -> list[Path]:
    return sorted(
        path
        for path in root.iterdir()
        if path.is_dir() and (path / "meta.json").exists()
    )


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="phone <-> recorder session pairing")
    parser.add_argument("phone", nargs="?", type=Path)
    parser.add_argument("p4", nargs="?", type=Path)
    parser.add_argument("--phone-root", type=Path, default=None)
    parser.add_argument("--p4-root", type=Path, default=None)
    parser.add_argument("--grid-hz", type=float, default=50.0)
    parser.add_argument("--lag-s", type=float, default=60.0)
    parser.add_argument("--min-corr", type=float, default=DESK_CORR_MAX)
    parser.add_argument("--tie-tol-s", type=float, default=1.0)
    parser.add_argument("--json", action="store_true")
    return parser


def main() -> int:
    args = build_parser().parse_args()
    if args.phone and args.p4:
        print(
            json.dumps(
                score(
                    args.phone,
                    args.p4,
                    grid_hz=args.grid_hz,
                    lag_s=args.lag_s,
                    tie_tol_s=args.tie_tol_s,
                ),
                indent=2,
            )
        )
        return 0
    if args.phone_root is None or args.p4_root is None:
        print(
            "give PHONE_DIR P4_DIR, or both --phone-root and --p4-root", file=sys.stderr
        )
        return 1

    phones = _phone_dirs(args.phone_root)
    recorders = _p4_dirs(args.p4_root)
    if not phones or not recorders:
        print(
            f"nothing to pair: {len(phones)} phone / {len(recorders)} recorder",
            file=sys.stderr,
        )
        return 1

    all_phones = sorted(path for path in args.phone_root.iterdir() if path.is_dir())
    unscorable = [path.name for path in all_phones if path not in phones]

    rows: list[dict] = []
    for phone in phones:
        for recorder in recorders:
            try:
                rows.append(
                    score(
                        phone,
                        recorder,
                        grid_hz=args.grid_hz,
                        lag_s=args.lag_s,
                        tie_tol_s=args.tie_tol_s,
                    )
                )
            except Exception as exc:  # a corrupt log must not stop the sweep
                rows.append(
                    {"phone": phone.name, "p4": recorder.name, "error": str(exc)}
                )

    best: dict[str, dict] = {}
    for row in rows:
        if "corr" not in row:
            continue
        current = best.get(row["phone"])
        key = (row["tie_ok"], row["corr"])
        if current is None or key > (current["tie_ok"], current["corr"]):
            best[row["phone"]] = row
    for row in rows:
        if "error" in row:
            best.setdefault(row["phone"], row)
    for row in best.values():
        if "corr" in row:
            row["rigid"] = bool(row["tie_ok"] and row["corr"] >= args.min_corr)

    if args.json:
        print(
            json.dumps(
                {"pairs": list(best.values()), "unscorable_phone_dirs": unscorable},
                indent=2,
            )
        )
    else:
        print(
            f"{'phone':<24}{'p4':<34}{'corr':>8}{'cover':>7}{'tie err s':>11}  verdict"
        )
        for name in sorted(best):
            row = best[name]
            if "error" in row:
                print(
                    f"{name:<24}{row.get('p4', ''):<34}{'-':>8}{'-':>7}"
                    f"{'-':>11}  {row['error']}"
                )
                continue
            if not row["tie_ok"]:
                verdict = "rejected: tie residual > tolerance"
            elif row["rigid"]:
                verdict = "RIGID pair"
            elif row["corr"] > 0.3:
                verdict = "desk-side"
            else:
                verdict = "no partner"
            print(
                f"{name:<24}{row['p4']:<34}{row['corr']:>8.3f}"
                f"{row['coverage']:>7.2f}{row['seed_error_s']:>11.3f}  "
                f"{verdict}"
            )
        if unscorable:
            print("\nphone directories without meta.json: " + ", ".join(unscorable))
        print(
            f"\n(desk-side control range up to {DESK_CORR_MAX}; rigid pairs "
            "expected near 1; tie residual must be under "
            f"{args.tie_tol_s:g} s)"
        )

    accepted = [row for row in best.values() if row.get("rigid")]
    if not accepted:
        print("no rigid pair found", file=sys.stderr)
        return 1
    return 0

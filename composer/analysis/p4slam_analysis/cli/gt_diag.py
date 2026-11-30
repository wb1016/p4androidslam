"""``p4slam-gt-diag``: explain why a ground-truth trajectory is wrong.

Acceptance answers whether a GT is usable. This tool answers what kind of
failure it is, offline and without rerunning the estimator:

1. gravity floor over time (static accelerometer against world Z),
2. GT versus the on-board filter, with best-fit world/body rotations,
3. GT versus pure gyro strapdown,
4. body-rate axis correlation, including a lag search that distinguishes a
   time-base error from an estimator or frame error,
5. the largest single-frame events, overlaid with feature-loss events.
"""

from __future__ import annotations

import argparse
import json
import re
from pathlib import Path

import numpy as np

from .. import gyroval, session, sync
from ..qa import rotate_by_quat
from ..resample import quat_conj, quat_mul, resample_quaternions

STATIC_GYRO_DPS = 2.0
STATIC_ACCEL_G_TOL = 0.15


def quat_to_rot(q: np.ndarray) -> np.ndarray:
    q = np.atleast_2d(q)
    norm = np.linalg.norm(q, axis=1, keepdims=True)
    q = q / np.where(norm > 0, norm, 1.0)
    w, x, y, z = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    rotation = np.empty((q.shape[0], 3, 3))
    rotation[:, 0, 0] = 1 - 2 * (y * y + z * z)
    rotation[:, 0, 1] = 2 * (x * y - w * z)
    rotation[:, 0, 2] = 2 * (x * z + w * y)
    rotation[:, 1, 0] = 2 * (x * y + w * z)
    rotation[:, 1, 1] = 1 - 2 * (x * x + z * z)
    rotation[:, 1, 2] = 2 * (y * z - w * x)
    rotation[:, 2, 0] = 2 * (x * z - w * y)
    rotation[:, 2, 1] = 2 * (y * z + w * x)
    rotation[:, 2, 2] = 1 - 2 * (x * x + y * y)
    return rotation


def rot_to_quat(rotation: np.ndarray) -> np.ndarray:
    trace = np.trace(rotation)
    if trace > 0:
        scale = np.sqrt(trace + 1.0) * 2
        q = np.array(
            [
                0.25 * scale,
                (rotation[2, 1] - rotation[1, 2]) / scale,
                (rotation[0, 2] - rotation[2, 0]) / scale,
                (rotation[1, 0] - rotation[0, 1]) / scale,
            ]
        )
    else:
        i = int(np.argmax(np.diag(rotation)))
        j, k = (i + 1) % 3, (i + 2) % 3
        scale = np.sqrt(1.0 + rotation[i, i] - rotation[j, j] - rotation[k, k]) * 2
        q = np.zeros(4)
        q[0] = (rotation[k, j] - rotation[j, k]) / scale
        q[1 + i] = 0.25 * scale
        q[1 + j] = (rotation[j, i] + rotation[i, j]) / scale
        q[1 + k] = (rotation[k, i] + rotation[i, k]) / scale
    return q / np.linalg.norm(q)


def geodesic_deg(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    a = a / np.linalg.norm(a, axis=1, keepdims=True)
    b = b / np.linalg.norm(b, axis=1, keepdims=True)
    dot = np.abs(np.einsum("ij,ij->i", a, b))
    return np.degrees(2.0 * np.arccos(np.clip(dot, 0.0, 1.0)))


def fit_rotation(source: np.ndarray, target: np.ndarray, *, frame: str) -> np.ndarray:
    """Best constant rotation for ``target = R(source)`` or ``(source)R``."""
    source_rot = quat_to_rot(source)
    target_rot = quat_to_rot(target)
    if frame == "world":
        accumulator = np.einsum("nij,nkj->ik", target_rot, source_rot)
    elif frame == "body":
        accumulator = np.einsum("nji,njk->ik", source_rot, target_rot)
    else:
        raise ValueError(frame)
    u, _, vt = np.linalg.svd(accumulator)
    sign = np.sign(np.linalg.det(u @ vt))
    return u @ np.diag([1.0, 1.0, sign]) @ vt


def fit_and_residual(
    source: np.ndarray, target: np.ndarray, *, frame: str
) -> tuple[float, float]:
    q = rot_to_quat(fit_rotation(source, target, frame=frame))
    if frame == "world":
        fitted = quat_mul(q, source)
    else:
        fitted = quat_mul(source, q)
    angle = float(np.degrees(2.0 * np.arccos(np.clip(abs(q[0]), 0.0, 1.0))))
    residual = float(np.median(geodesic_deg(target, fitted)))
    return angle, residual


def body_rates(ts_ns: np.ndarray, quats: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    t = np.asarray(ts_ns, dtype=np.int64).astype(np.float64) * 1e-9
    q = np.asarray(quats, dtype=np.float64).reshape(-1, 4)
    q = q / np.linalg.norm(q, axis=1, keepdims=True)
    delta = quat_mul(quat_conj(q[:-1]), q[1:])
    delta = delta / np.linalg.norm(delta, axis=1, keepdims=True)
    vector = delta[:, 1:]
    sine = np.linalg.norm(vector, axis=1)
    angle = 2.0 * np.arctan2(sine, np.clip(delta[:, 0], -1.0, 1.0))
    rotation_vector = np.where(
        sine[:, None] > 1e-12, vector * (angle / np.maximum(sine, 1e-12))[:, None], 0.0
    )
    dt = np.maximum(np.diff(t), 1e-9)
    return (
        ((t[:-1] + t[1:]) * 0.5 * 1e9).astype(np.int64),
        rotation_vector / dt[:, None],
    )


def rate_series(
    t_mid_ns: np.ndarray,
    rates: np.ndarray,
    gyro: np.ndarray,
    *,
    t0_ns: int,
    window_s: float,
) -> list[dict]:
    out = []
    edges = np.arange(t0_ns, int(t_mid_ns[-1]) + 1, int(window_s * 1e9))
    for low, high in zip(edges[:-1], edges[1:]):
        selected = (t_mid_ns >= low) & (t_mid_ns < high)
        if int(selected.sum()) < 20:
            continue
        with np.errstate(invalid="ignore", divide="ignore"):
            correlation = np.corrcoef(
                np.column_stack([rates[selected], gyro[selected]]).T
            )[:3, 3:]
        out.append(
            {
                "t0_s": round((low - t0_ns) / 1e9, 1),
                "corr": [round(float(correlation[i, i]), 3) for i in range(3)],
            }
        )
    return out


def rate_axis_check(
    name: str,
    ts_ns: np.ndarray,
    quats: np.ndarray,
    *,
    imu_ts_ns: np.ndarray,
    imu_omega: np.ndarray,
    series_window_s: float | None = None,
) -> dict:
    """Compare body-rate axes and signs against the IMU gyro."""
    t_mid, rates = body_rates(ts_ns, quats)
    keep = np.isfinite(rates).all(axis=1)
    t_mid, rates = t_mid[keep], rates[keep]
    if t_mid.size < 10:
        return {"stream": name, "error": "too few samples"}
    gyro = np.column_stack(
        [
            np.interp(
                t_mid.astype(np.float64),
                imu_ts_ns.astype(np.float64),
                imu_omega[:, axis],
            )
            for axis in range(3)
        ]
    )
    usable = np.isfinite(gyro).all(axis=1)
    rates, gyro = rates[usable], gyro[usable]

    with np.errstate(invalid="ignore", divide="ignore"):
        correlation = np.corrcoef(np.column_stack([rates, gyro]).T)[:3, 3:]
        ratio = np.median(np.abs(rates), axis=0) / np.maximum(
            np.median(np.abs(gyro), axis=0), 1e-12
        )

    dt = (
        float(np.median(np.diff(t_mid[usable].astype(np.float64)))) * 1e-9
        if int(usable.sum()) > 2
        else 0.004
    )
    max_steps = int(round(1.0 / max(dt, 1e-6)))
    best = [{"abs_corr": 0.0, "lag_s": 0.0} for _ in range(3)]
    for shift in range(-max_steps, max_steps + 1):
        a = rates[max(0, -shift) : rates.shape[0] + min(0, -shift)]
        b = gyro[max(0, shift) : gyro.shape[0] + min(0, shift)]
        count = min(a.shape[0], b.shape[0])
        if count < 50:
            continue
        with np.errstate(invalid="ignore", divide="ignore"):
            value = np.corrcoef(np.column_stack([a[:count], b[:count]]).T)[:3, 3:]
        for axis in range(3):
            if abs(value[axis, axis]) > best[axis]["abs_corr"]:
                best[axis] = {
                    "abs_corr": round(float(abs(value[axis, axis])), 3),
                    "lag_s": round(float(shift * dt), 3),
                }

    out = {
        "stream": name,
        "samples": int(rates.size),
        "corr_gt_axis_by_imu_axis": np.round(correlation, 3).tolist(),
        "median_abs_rate_ratio": np.round(ratio, 3).tolist(),
        "best_axis_match": [int(np.argmax(np.abs(correlation[i]))) for i in range(3)],
        "diag_corr": [round(float(correlation[i, i]), 3) for i in range(3)],
        "lag_search": best,
    }
    if series_window_s:
        out["series"] = rate_series(
            t_mid[usable], rates, gyro, t0_ns=int(t_mid[0]), window_s=series_window_s
        )
    return out


_PROGRESS_RE = re.compile(r"\[rvio-frontend\]\s+(\d+)\s+frames")


def parse_vio_log(path: Path, *, fps: float = 240.0) -> dict:
    if not path.exists():
        return {"available": False}
    frames = 0
    events: list[float] = []
    for line in path.read_text(errors="replace").splitlines():
        match = _PROGRESS_RE.search(line)
        if match:
            frames = int(match.group(1))
        elif "lost all features" in line:
            events.append(frames / fps)
    return {
        "available": True,
        "events": len(events),
        "first_s": round(events[0], 1) if events else None,
        "beyond_1s": sum(1 for value in events if value > 1.0),
        "event_s": [round(value, 3) for value in events],
    }


def event_timeline(
    gt_ts: np.ndarray,
    gt_q: np.ndarray,
    gt_pos: np.ndarray,
    *,
    lost_events_s: list[float] | None = None,
    top: int = 8,
    window_s: float = 1.5,
) -> list[dict]:
    t = np.asarray(gt_ts, dtype=np.int64)
    q = np.asarray(gt_q, dtype=np.float64).reshape(-1, 4)
    p = np.asarray(gt_pos, dtype=np.float64).reshape(-1, 3)
    n = int(min(t.size, q.shape[0], p.shape[0]))
    if n < 3:
        return []
    t, q, p = t[:n], q[:n], p[:n]
    q = q / np.linalg.norm(q, axis=1, keepdims=True)
    dot = np.abs(np.einsum("ij,ij->i", q[:-1], q[1:]))
    attitude = np.degrees(2.0 * np.arccos(np.clip(dot, 0.0, 1.0)))
    position = np.linalg.norm(np.diff(p, axis=0), axis=1)
    t_rel = (t[:-1].astype(np.float64) + t[1:]) * 0.5e-9 - float(t[0]) * 1e-9
    lost = np.asarray(lost_events_s or [], dtype=np.float64)

    ranked: list[dict] = []
    for metric, values in (("attitude_deg", attitude), ("position_m", position)):
        for index in np.argsort(values)[-top:][::-1]:
            if values[index] <= 0:
                continue
            near = (
                int((np.abs(lost - t_rel[index]) <= window_s).sum())
                if lost.size
                else None
            )
            ranked.append(
                {
                    "metric": metric,
                    "t_s": round(float(t_rel[index]), 3),
                    "row": int(index),
                    "attitude_deg": round(float(attitude[index]), 2),
                    "position_m": round(float(position[index]), 3),
                    "lost_features_within_1.5s": near,
                }
            )
    seen: set[int] = set()
    unique = []
    for event in ranked:
        if event["row"] in seen:
            continue
        seen.add(event["row"])
        unique.append(event)
    unique.sort(key=lambda event: event["t_s"])
    for event in unique:
        del event["row"]
    return unique


def static_gravity_dev(
    gt_ts: np.ndarray,
    gt_q: np.ndarray,
    *,
    accel_ts: np.ndarray,
    accel_g: np.ndarray,
    gyro_ts: np.ndarray,
    gyro_dps: np.ndarray,
):
    accel_ok = np.isfinite(accel_g).all(axis=1)
    gyro_ok = np.isfinite(gyro_dps).all(axis=1)
    accel_ts, accel = np.asarray(accel_ts)[accel_ok], np.asarray(accel_g)[accel_ok]
    gyro_ts, gyro = np.asarray(gyro_ts)[gyro_ok], np.asarray(gyro_dps)[gyro_ok]
    if accel_ts.size == 0 or gyro_ts.size == 0:
        return np.zeros(0), np.zeros(0)
    rate = np.linalg.norm(gyro, axis=1)
    at_accel = np.interp(
        accel_ts.astype(np.float64),
        gyro_ts.astype(np.float64),
        rate,
        left=np.inf,
        right=np.inf,
    )
    magnitude = np.linalg.norm(accel, axis=1)
    static = (at_accel < STATIC_GYRO_DPS) & (
        np.abs(magnitude - 1.0) < STATIC_ACCEL_G_TOL
    )
    static &= (accel_ts >= gt_ts[0]) & (accel_ts <= gt_ts[-1])
    if not static.any():
        return np.zeros(0), np.zeros(0)
    index = np.clip(np.searchsorted(gt_ts, accel_ts), 0, gt_ts.size - 1)
    previous = np.clip(index - 1, 0, gt_ts.size - 1)
    index = np.where(
        np.abs(accel_ts.astype(np.float64) - gt_ts[previous])
        < np.abs(accel_ts.astype(np.float64) - gt_ts[index]),
        previous,
        index,
    )
    selected = gt_q[index][static]
    selected = selected / np.linalg.norm(selected, axis=1, keepdims=True)
    world = rotate_by_quat(selected, accel[static])
    deviation = np.degrees(
        np.arccos(
            np.clip(
                np.abs(world[:, 2]) / np.maximum(np.linalg.norm(world, axis=1), 1e-9),
                -1.0,
                1.0,
            )
        )
    )
    return accel_ts[static], deviation


def _overall_floor(deviation: np.ndarray) -> dict | None:
    if deviation.size < 50:
        return None
    return {
        "static_samples": int(deviation.size),
        "median_deg": round(float(np.median(deviation)), 2),
        "p90_deg": round(float(np.percentile(deviation, 90)), 2),
    }


def _overall_vqf(gt_q: np.ndarray, vqf: np.ndarray, usable: np.ndarray) -> dict | None:
    if int(usable.sum()) < 10:
        return None
    gt, vqf = gt_q[usable], vqf[usable]
    raw = geodesic_deg(gt, vqf)
    out = {"median_deg": round(float(np.median(raw)), 2)}
    for frame in ("world", "body"):
        angle, residual = fit_and_residual(vqf, gt, frame=frame)
        out[f"fit_{frame}_deg"] = round(angle, 2)
        out[f"resid_{frame}_deg"] = round(residual, 2)
    return out


def diagnose(
    session_dir: Path,
    *,
    gt_path: Path | None = None,
    bin_s: float = 20.0,
    t_range: tuple[float, float] | None = None,
) -> dict:
    paths = session.SessionPaths(Path(session_dir))
    if gt_path is None:
        gt_path = paths.gt_csv
        if not gt_path.exists():
            rejected = paths.gt_csv.with_name("gt_orientation.rejected.csv")
            if rejected.exists():
                gt_path = rejected
    gt_ts, gt_q, gt_pos = session.load_gt(gt_path)

    p4 = session.load_p4_imu(paths.p4_imu())
    seed, seed_source = sync.coarse_offset_ns(paths.phone_meta, paths.p4_meta)
    t_common = p4["ts_ns"] + int(round(seed))
    fused_ts, fused_q = session.load_fused(paths.p4_fused_bin)
    fused_ts = fused_ts + int(round(seed))

    t0, t1 = int(gt_ts[0]), int(gt_ts[-1])
    if t_range is not None:
        t0 = max(t0, int(gt_ts[0] + t_range[0] * 1e9))
        t1 = min(t1, int(gt_ts[0] + t_range[1] * 1e9))
    span_s = (t1 - t0) / 1e9
    edges = np.arange(t0, t1 + 1, int(bin_s * 1e9))
    if edges.size < 2:
        edges = np.array([t0, t1 + 1], dtype=np.int64)

    accel_t, deviation = static_gravity_dev(
        gt_ts,
        gt_q,
        accel_ts=t_common,
        accel_g=p4["accel"],
        gyro_ts=t_common,
        gyro_dps=p4["gyro"],
    )

    vqf_on_gt = resample_quaternions(fused_ts, fused_q, gt_ts, max_gap_s=0.1)
    vqf_ok = np.isfinite(vqf_on_gt).all(axis=1)
    gyro_q, gaps = gyroval.strapdown_gyro(t_common, p4["gyro"])
    gyro_on_gt = resample_quaternions(t_common, gyro_q, gt_ts, max_gap_s=0.1)
    gyro_ok = np.isfinite(gyro_on_gt).all(axis=1)

    bins = []
    for low, high in zip(edges[:-1], edges[1:]):
        selected = (gt_ts >= low) & (gt_ts < high)
        entry: dict = {
            "t0_s": round((low - t0) / 1e9, 1),
            "t1_s": round((high - t0) / 1e9, 1),
        }
        chosen = selected & vqf_ok
        if int(chosen.sum()) >= 10:
            gt_block, vqf_block = gt_q[chosen], vqf_on_gt[chosen]
            raw = geodesic_deg(gt_block, vqf_block)
            vqf_entry = {
                "n": int(chosen.sum()),
                "raw_median_deg": round(float(np.median(raw)), 2),
            }
            for frame in ("world", "body"):
                angle, residual = fit_and_residual(vqf_block, gt_block, frame=frame)
                vqf_entry[f"fit_{frame}_deg"] = round(angle, 2)
                vqf_entry[f"resid_{frame}_deg"] = round(residual, 2)
            entry["vqf"] = vqf_entry
        chosen = selected & vqf_ok & gyro_ok
        if int(chosen.sum()) >= 10:
            relative_gt = quat_mul(quat_conj(gt_q[chosen][0]), gt_q[chosen])
            relative_gyro = quat_mul(
                quat_conj(gyro_on_gt[chosen][0]), gyro_on_gt[chosen]
            )
            error = geodesic_deg(relative_gt, relative_gyro)
            entry["gyro_disagreement_median_deg"] = round(float(np.median(error)), 2)
            entry["gyro_disagreement_final_deg"] = round(float(error[-1]), 2)
        chosen = (accel_t >= low) & (accel_t < high)
        if int(chosen.sum()) >= 5:
            entry["floor"] = {
                "static_samples": int(chosen.sum()),
                "median_deg": round(float(np.median(deviation[chosen])), 2),
                "p90_deg": round(float(np.percentile(deviation[chosen], 90)), 2),
            }
        bins.append(entry)

    omega = p4["gyro"] * (np.pi / 180.0)
    series_s = 4.0 if t_range is None else min(4.0, bin_s * 2)
    rates = {
        "gt": rate_axis_check(
            "gt",
            gt_ts,
            gt_q,
            imu_ts_ns=t_common,
            imu_omega=omega,
            series_window_s=series_s,
        ),
        "vqf": rate_axis_check(
            "vqf", fused_ts, fused_q, imu_ts_ns=t_common, imu_omega=omega
        ),
    }
    vio_log = parse_vio_log(paths.composer_dir / "vio_log.txt")
    events = event_timeline(gt_ts, gt_q, gt_pos, lost_events_s=vio_log.get("event_s"))

    return {
        "session": Path(session_dir).name,
        "gt": str(gt_path),
        "seed_source": seed_source,
        "span_s": round(span_s, 1),
        "range_s": t_range,
        "bin_s": bin_s,
        "gyro_stream_gaps": gaps,
        "floor_overall": _overall_floor(deviation),
        "vqf_overall": _overall_vqf(gt_q, vqf_on_gt, vqf_ok),
        "rates": rates,
        "vio_log": vio_log,
        "events": events,
        "bins": bins,
    }


def print_report(report: dict) -> None:
    print(
        f"{report['session']}  span {report['span_s']} s, bins of "
        f"{report['bin_s']} s, seed={report['seed_source']}"
    )
    print(f"  floor overall : {report['floor_overall']}")
    print(f"  vs VQF overall: {report['vqf_overall']}")
    for key in ("gt", "vqf"):
        entry = report.get("rates", {}).get(key, {})
        print(
            f"  body-rate corr {key:>3}: "
            f"{entry.get('corr_gt_axis_by_imu_axis')}  "
            f"diag={entry.get('diag_corr')} "
            f"axis-match={entry.get('best_axis_match')} "
            f"ratio={entry.get('median_abs_rate_ratio')}"
        )
        print(f"                   lag|corr|max over 1 s: {entry.get('lag_search')}")
    series = report.get("rates", {}).get("gt", {}).get("series")
    if series:
        print("  GT rate correlation per window (x,y,z versus IMU gyro):")
        for row in series:
            bar = "".join(
                "X" if abs(value) > 0.5 else ("+" if abs(value) > 0.2 else ".")
                for value in row["corr"]
            )
            print(f"    {row['t0_s']:>6.1f}s {row['corr']}  {bar}")
    log = report.get("vio_log", {})
    if log.get("available"):
        print(
            f"  VIO log: {log.get('events')} lost-feature events "
            f"(first at ~{log.get('first_s')} s, "
            f"{log.get('beyond_1s')} after 1 s)"
        )
    events = report.get("events") or []
    if events:
        print("  largest single-frame events, with feature-loss context:")
        for event in events:
            near = event.get("lost_features_within_1.5s")
            print(
                f"    t={event['t_s']:>8.2f}s  "
                f"attitude={event['attitude_deg']:>8.2f} deg  "
                f"position={event['position_m']:>12.3f} m  "
                f"lost-features +/-1.5s="
                f"{'n/a' if near is None else near}"
            )
    print(
        f"  {'bin(s)':>11} | {'floor med':>9} {'n':>6} | {'vqf raw':>8} "
        f"{'fitW':>6} {'resW':>6} {'fitB':>6} {'resB':>6} | "
        f"{'gyro err':>8}"
    )
    for entry in report["bins"]:
        floor = entry.get("floor", {})
        vqf = entry.get("vqf", {})
        print(
            f"  {entry['t0_s']:>5.0f}-{entry['t1_s']:<5.0f} | "
            f"{floor.get('median_deg', float('nan')):>9} "
            f"{floor.get('static_samples', 0):>6} | "
            f"{vqf.get('raw_median_deg', float('nan')):>8} "
            f"{vqf.get('fit_world_deg', float('nan')):>6} "
            f"{vqf.get('resid_world_deg', float('nan')):>6} "
            f"{vqf.get('fit_body_deg', float('nan')):>6} "
            f"{vqf.get('resid_body_deg', float('nan')):>6} | "
            f"{entry.get('gyro_disagreement_median_deg', float('nan')):>8}"
        )
    print(
        "\nReading: a floor near zero at the start and growing points to "
        "estimator drift;\n  large from the first bin points to the "
        "initialization or convention. Rates that\n  match while GT versus "
        "strapdown takes single-frame steps points to the update\n  side, "
        "typically the camera-IMU seed."
    )


def main() -> int:
    parser = argparse.ArgumentParser(
        description="explain why a ground-truth trajectory is wrong"
    )
    parser.add_argument("session", type=Path)
    parser.add_argument("--gt", type=Path, default=None)
    parser.add_argument("--bin-s", type=float, default=20.0)
    parser.add_argument(
        "--range",
        dest="t_range",
        default=None,
        metavar="A:B",
        help="restrict to seconds A..B of the GT",
    )
    parser.add_argument("--json", type=Path, default=None)
    args = parser.parse_args()

    t_range = None
    if args.t_range:
        start, stop = (float(value) for value in args.t_range.split(":"))
        t_range = (start, stop)
    report = diagnose(args.session, gt_path=args.gt, bin_s=args.bin_s, t_range=t_range)
    print_report(report)
    if args.json:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(json.dumps(report, indent=2))
        print(f"\nwritten: {args.json}")
    return 0

"""Gyro strapdown cross-validation of an orientation stream.

The method is independent of any estimator:

1. integrate the body-frame gyro with exact exponential steps,
2. express both the candidate attitude and the integrated attitude relative to
   their first sample,
3. compare the relative orientations sample by sample.

The net start-to-end angle is a poor indicator: a long trajectory can cancel
to almost zero. The accumulated path lengths, their ratio, and the cumulative
disagreement are the useful numbers.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np

from . import session
from .resample import quat_conj, quat_mul, resample_quaternions

GAP_S = 0.10


def _rotvec_to_quat(rotation: np.ndarray) -> np.ndarray:
    angle = float(np.linalg.norm(rotation))
    if angle < 1e-12:
        return np.array([1.0, 0.0, 0.0, 0.0])
    scale = np.sin(angle / 2.0) / angle
    return np.array(
        [
            np.cos(angle / 2.0),
            rotation[0] * scale,
            rotation[1] * scale,
            rotation[2] * scale,
        ]
    )


def strapdown_gyro(ts_ns: np.ndarray, gyro_dps: np.ndarray) -> tuple[np.ndarray, int]:
    """Integrate the gyro in the body frame; returns (quaternions, gap count).

    The attitude starts at identity. Steps longer than ``GAP_S`` are integrated
    with the rate held constant but counted, so callers can distrust the metric
    on a gappy stream.
    """
    t = np.asarray(ts_ns, dtype=np.int64)
    gyro = np.asarray(gyro_dps, dtype=np.float64).reshape(-1, 3)
    if t.size != gyro.shape[0]:
        raise ValueError("ts_ns and gyro_dps must have the same length")
    quats = np.zeros((t.size, 4))
    if t.size:
        quats[0] = (1.0, 0.0, 0.0, 0.0)
    gaps = 0
    for index in range(1, t.size):
        dt = (t[index] - t[index - 1]) * 1e-9
        if dt <= 0.0:
            continue
        if dt > GAP_S:
            gaps += 1
        rotation = gyro[index - 1] * (np.pi / 180.0) * dt
        quats[index] = quat_mul(quats[index - 1], _rotvec_to_quat(rotation))
    return quats, gaps


def _angle_deg(q: np.ndarray) -> np.ndarray:
    w = np.clip(np.abs(np.atleast_2d(q)[:, 0]), 0.0, 1.0)
    return np.degrees(2.0 * np.arccos(w))


def path_length_deg(relative_quats: np.ndarray) -> float:
    """Accumulated rotation angle of a relative-orientation sequence."""
    if relative_quats.shape[0] < 2:
        return 0.0
    steps = quat_mul(quat_conj(relative_quats[:-1]), relative_quats[1:])
    return float(np.sum(_angle_deg(steps)))


def evaluate(
    gt_ts_ns: np.ndarray,
    gt_quat: np.ndarray,
    imu_ts_ns: np.ndarray,
    imu_gyro_dps: np.ndarray,
    *,
    window_s: float = 5.0,
) -> dict:
    """Compare GT with pure gyro integration over the common time span."""
    gt_t = np.asarray(gt_ts_ns, dtype=np.int64)
    gt_q = np.asarray(gt_quat, dtype=np.float64).reshape(-1, 4)
    lo = max(int(gt_t[0]), int(imu_ts_ns[0]))
    hi = min(int(gt_t[-1]), int(imu_ts_ns[-1]))
    if hi <= lo:
        raise ValueError("GT and IMU streams do not overlap in time")

    integrated, gaps = strapdown_gyro(imu_ts_ns, imu_gyro_dps)
    selected = (gt_t >= lo) & (gt_t <= hi)
    t, reference = gt_t[selected], gt_q[selected]
    if t.size < 2:
        raise ValueError("fewer than 2 GT samples inside the overlap")
    gyro_on_gt = resample_quaternions(imu_ts_ns, integrated, t)
    usable = np.isfinite(gyro_on_gt).all(axis=1)
    t, reference, gyro_on_gt = t[usable], reference[usable], gyro_on_gt[usable]

    rel_reference = quat_mul(quat_conj(reference[0]), reference)
    rel_gyro = quat_mul(quat_conj(gyro_on_gt[0]), gyro_on_gt)
    error = _angle_deg(quat_mul(quat_conj(rel_reference), rel_gyro))
    span_s = (t[-1] - t[0]) * 1e-9

    path_reference = path_length_deg(rel_reference)
    path_gyro = path_length_deg(rel_gyro)
    ratio = path_reference / path_gyro if path_gyro > 0 else float("nan")

    n_windows = max(1, int(span_s // window_s))
    window_ratios = []
    bounds = np.linspace(0, t.size, n_windows + 1, dtype=int)
    for start, stop in zip(bounds[:-1], bounds[1:]):
        if stop - start < 2:
            continue
        window_reference = path_length_deg(rel_reference[start:stop])
        window_gyro = path_length_deg(rel_gyro[start:stop])
        if window_gyro > 1e-9:
            window_ratios.append(window_reference / window_gyro)

    def rates(relative: np.ndarray) -> np.ndarray:
        if relative.shape[0] < 2:
            return np.zeros(0)
        angles = _angle_deg(quat_mul(quat_conj(relative[:-1]), relative[1:]))
        dt = np.diff(t.astype(np.float64)) * 1e-9
        return angles / np.maximum(dt, 1e-9)

    rate_gyro = rates(rel_gyro)
    rate_reference = rates(rel_reference)
    rate_difference = (
        float(np.median(np.abs(rate_gyro - rate_reference)))
        if rate_reference.size
        else float("nan")
    )

    return {
        "samples": int(t.size),
        "span_s": float(span_s),
        "stream_gaps": int(gaps),
        "path_length_deg": {
            "gt": path_reference,
            "gyro": path_gyro,
            "ratio_gt_over_gyro": ratio,
            "window_s": float(window_s),
            "window_ratio_min": (
                float(np.min(window_ratios)) if window_ratios else float("nan")
            ),
            "window_ratio_max": (
                float(np.max(window_ratios)) if window_ratios else float("nan")
            ),
        },
        "cumulative_disagreement_deg": {
            "final": float(error[-1]),
            "median": float(np.median(error)),
            "max": float(error.max()),
            "rate_deg_per_s": (
                float(error[-1] / span_s) if span_s > 0 else float("nan")
            ),
        },
        "rate_match_median_abs_deg_per_s": rate_difference,
        "net_gt_angle_deg": float(_angle_deg(rel_reference[-1])[0]),
        "note": (
            "judge with path length and cumulative disagreement; the net "
            "start-to-end angle can cancel along the path"
        ),
    }


def load_session_imu(
    session_dir, source: str = "phone"
) -> tuple[np.ndarray, np.ndarray]:
    """Load a session's gyro stream for cross-validation.

    ``phone`` uses the phone log on the camera timeline. ``p4`` prefers the
    clock-mapped ``composer/vio_imu.csv`` and falls back to the raw P4 stream,
    which is only comparable with a GT in the same time base.
    """
    paths = session.SessionPaths(Path(session_dir))
    if source == "phone":
        data = session.load_phone_imu(paths.phone_imu_csv)
        mask = data["gyro_mask"]
        return data["ts_ntp_ns"][mask], data["gyro"][mask]
    if source == "p4":
        mapped = paths.composer_dir / "vio_imu.csv"
        if mapped.exists():
            data = session.load_vio_imu(mapped)
            return data["ts_ntp_ns"], data["gyro"]
        p4 = session.load_p4_imu(paths.p4_imu())
        return p4["ts_ns"], p4["gyro"]
    raise ValueError(f"unknown IMU source {source!r} (expected phone or p4)")

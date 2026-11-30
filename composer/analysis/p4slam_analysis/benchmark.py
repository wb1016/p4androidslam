"""Orientation benchmark metrics aware of unobservable yaw.

A six-axis orientation filter has no magnetometer, so its yaw drifts while a
visual-inertial trajectory has an absolute world frame. Raw geodesic error
therefore mixes two different effects. The report separates:

- absolute geodesic error,
- geodesic error of relative orientation over a time window (drift-free),
- roll/pitch and yaw errors,
- yaw drift in degrees per minute.
"""

from __future__ import annotations

import numpy as np

from .resample import quat_conj, quat_mul


def geodesic_error_series_deg(q_est: np.ndarray, q_ref: np.ndarray) -> np.ndarray:
    difference = quat_mul(quat_conj(q_est), q_ref)
    w = np.clip(np.abs(difference[:, 0]), 0.0, 1.0)
    return np.degrees(2.0 * np.arccos(w))


def relative_error_deg(
    q_est: np.ndarray, q_ref: np.ndarray, t_ns: np.ndarray, window_s: float = 1.0
) -> np.ndarray:
    """Geodesic error of the change in orientation over each window."""
    t = np.asarray(t_ns, dtype=np.float64)
    est = np.asarray(q_est, dtype=np.float64).reshape(-1, 4)
    ref = np.asarray(q_ref, dtype=np.float64).reshape(-1, 4)
    n = min(t.size, est.shape[0], ref.shape[0])
    if n < 2:
        return np.zeros(0, dtype=np.float64)
    t, est, ref = t[:n], est[:n], ref[:n]
    later = np.searchsorted(t, t + window_s * 1e9)
    past_end = np.flatnonzero(later >= n)
    last = int(past_end[0]) if past_end.size else n - 1
    last = min(last, n - 1)
    if last <= 0:
        return np.zeros(0, dtype=np.float64)
    out = np.empty(last, dtype=np.float64)
    for start in range(0, last, 1 << 18):
        stop = min(start + (1 << 18), last)
        first = np.arange(start, stop)
        second = later[start:stop]
        delta_est = quat_mul(quat_conj(est[first]), est[second])
        delta_ref = quat_mul(quat_conj(ref[first]), ref[second])
        delta_est /= np.linalg.norm(delta_est, axis=1, keepdims=True)
        delta_ref /= np.linalg.norm(delta_ref, axis=1, keepdims=True)
        out[start:stop] = geodesic_error_series_deg(delta_est, delta_ref)
    return out


def roll_pitch_yaw_deg(q: np.ndarray) -> np.ndarray:
    """ZYX Euler angles ``(roll, pitch, yaw)`` in degrees."""
    q = np.asarray(q, dtype=np.float64).reshape(-1, 4)
    out = np.empty((q.shape[0], 3), dtype=np.float64)
    for start in range(0, q.shape[0], 1 << 18):
        stop = min(start + (1 << 18), q.shape[0])
        block = q[start:stop]
        norm = np.linalg.norm(block, axis=1, keepdims=True)
        block = block / np.where(norm > 0, norm, 1.0)
        w, x, y, z = block[:, 0], block[:, 1], block[:, 2], block[:, 3]
        r00 = 1.0 - 2.0 * (y * y + z * z)
        r10 = 2.0 * (x * y + w * z)
        r20 = 2.0 * (x * z - w * y)
        r21 = 2.0 * (y * z + w * x)
        r22 = 1.0 - 2.0 * (x * x + y * y)
        out[start:stop, 0] = np.degrees(np.arctan2(r21, r22))
        out[start:stop, 1] = np.degrees(np.arcsin(np.clip(-r20, -1.0, 1.0)))
        out[start:stop, 2] = np.degrees(np.arctan2(r10, r00))
    return out


def yaw_drift_deg_per_min(
    t_ns: np.ndarray, q_est: np.ndarray, q_ref: np.ndarray
) -> float:
    """Slope of the yaw error over time, unwrapped across the ±180° seam."""
    minutes = (np.asarray(t_ns, dtype=np.float64) - np.asarray(t_ns)[0]) / 60e9
    yaw_error = roll_pitch_yaw_deg(q_est)[:, 2] - roll_pitch_yaw_deg(q_ref)[:, 2]
    yaw_error = np.degrees(np.unwrap(np.radians(yaw_error)))
    if minutes.size < 2:
        return 0.0
    return float(np.polyfit(minutes, yaw_error, 1)[0])


def _abs_stats(values: np.ndarray) -> dict:
    values = np.abs(np.asarray(values, dtype=np.float64))
    if values.size == 0:
        return {}
    return {
        "median": float(np.median(values)),
        "p90": float(np.percentile(values, 90)),
        "max": float(values.max()),
    }


def compare(
    q_est: np.ndarray,
    q_ref: np.ndarray,
    t_ns: np.ndarray,
    *,
    valid: np.ndarray | None = None,
    window_s: float = 1.0,
) -> dict:
    """Build the ``benchmark.json`` report for VQF versus GT.

    ``valid`` masks rows interpolated across a dropout; those orientations were
    fabricated by interpolation and must not enter the statistics.
    """
    est = np.asarray(q_est, dtype=np.float64).reshape(-1, 4)
    ref = np.asarray(q_ref, dtype=np.float64).reshape(-1, 4)
    t = np.asarray(t_ns, dtype=np.int64)
    if est.shape != ref.shape or est.shape[0] != t.size:
        raise ValueError("q_est, q_ref and t_ns must have matching lengths")
    usable = np.isfinite(est).all(axis=1) & np.isfinite(ref).all(axis=1)
    if valid is not None:
        usable &= np.asarray(valid, dtype=bool)
    invalid = int((~usable).sum())
    t, est, ref = t[usable], est[usable], ref[usable]
    out: dict = {
        "n_samples": int(t.size),
        "n_invalid": invalid,
        "window_s": float(window_s),
    }
    if t.size < 2:
        out["note"] = "too few valid paired orientations"
        return out
    out["geodesic_abs_deg"] = _abs_stats(geodesic_error_series_deg(est, ref))
    relative = relative_error_deg(est, ref, t.astype(np.float64), window_s=window_s)
    if relative.size:
        out["geodesic_window_deg"] = _abs_stats(relative)
    est_rpy = roll_pitch_yaw_deg(est)
    ref_rpy = roll_pitch_yaw_deg(ref)
    out["roll_err_deg"] = _abs_stats(est_rpy[:, 0] - ref_rpy[:, 0])
    out["pitch_err_deg"] = _abs_stats(est_rpy[:, 1] - ref_rpy[:, 1])
    yaw_error = (est_rpy[:, 2] - ref_rpy[:, 2] + 180.0) % 360.0 - 180.0
    out["yaw_err_deg"] = _abs_stats(yaw_error)
    out["yaw_drift_deg_per_min"] = yaw_drift_deg_per_min(t.astype(np.float64), est, ref)
    out["note"] = (
        "absolute geodesic error includes yaw drift; use "
        "geodesic_window_deg for drift-free agreement"
    )
    return out

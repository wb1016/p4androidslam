"""Clock alignment between the phone and P4 time bases.

Each stream gets an affine model

    t_common = t_stream + offset_ns + drift * (t_stream - t0_ns)

fitted from a gyro cross-correlation. The devices are rigidly mounted at an
arbitrary relative rotation, so the fit correlates the rotation-invariant gyro
magnitude (or sums per-axis correlations for streams known to share a frame).
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .resample import resample_vector
from .session import PHONE_IMU_COLUMNS


@dataclass
class ClockModel:
    """Affine map from a stream's timestamps to the common timeline."""

    offset_ns: float
    drift: float = 0.0
    t0_ns: float = 0.0

    def to_common(self, t_stream_ns):
        t = np.asarray(t_stream_ns, dtype=np.float64)
        return t + self.offset_ns + self.drift * (t - self.t0_ns)

    def to_stream(self, t_common_ns):
        t = np.asarray(t_common_ns, dtype=np.float64)
        return (t - self.offset_ns + self.drift * self.t0_ns) / (1.0 + self.drift)


@dataclass
class ClockFit:
    model: ClockModel
    window_centers_ns: np.ndarray
    offsets_ns: np.ndarray
    residuals_ns: np.ndarray
    peak_correlations: np.ndarray
    rms_residual_ns: float


def repair_ntp_steps(
    ts_ntp_ns: np.ndarray, ts_mono_ns: np.ndarray, *, tol_ns: int = 1_000_000
) -> tuple[np.ndarray, dict]:
    """Rebuild a UTC column that stepped during the session.

    The monotonic column never steps, so a backward jump in the UTC column
    larger than ``tol_ns`` is a wall-clock correction. Rebuilding
    ``ts_ntp = ts_mono + best_offset`` with the final segment's offset restores
    one strictly increasing affine timeline.
    """
    t_ntp = np.asarray(ts_ntp_ns, dtype=np.int64)
    t_mono = np.asarray(ts_mono_ns, dtype=np.int64)
    if t_ntp.size != t_mono.size:
        raise ValueError("ts_ntp_ns and ts_mono_ns must have the same length")
    if t_ntp.size < 2:
        return t_ntp, {"detected": False}
    backward = np.flatnonzero(np.diff(t_ntp) < -tol_ns)
    if backward.size == 0:
        return t_ntp, {"detected": False}
    delta = t_ntp - t_mono
    steps = np.diff(delta)[backward]
    best = int(delta[-1])
    info = {
        "detected": True,
        "backward_jumps": int(backward.size),
        "step_ns": int(np.median(steps)),
        "best_offset_ns": best,
        "rebuilt_from": "ts_mono_ns + final-segment offset",
    }
    return (t_mono + best).astype(np.int64), info


def write_vio_imu(path, p4: dict, model: ClockModel, *, stamp_ns=None) -> Path:
    """Write the clock-mapped P4 stream consumed by the VIO front-end.

    The nine columns match ``phone/imu_raw.csv`` so the C++ reader is shared.
    ``ts_ntp_ns`` is the P4 stamp mapped onto the camera timeline;
    ``ts_mono_ns`` keeps the raw P4 stamp as provenance; ``ts_gps_ns`` is 0
    because the P4 has no GPS receiver.
    """
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    t_p4 = np.asarray(p4["ts_ns"], dtype=np.int64)
    t_camera = np.rint(model.to_stream(t_p4.astype(np.float64))).astype(np.int64)
    t_stamp = t_p4 if stamp_ns is None else np.asarray(stamp_ns, dtype=np.int64)
    gyro = np.asarray(p4["gyro"], dtype=np.float64)
    accel = np.asarray(p4["accel"], dtype=np.float64)
    table = np.empty(
        t_p4.size,
        dtype=np.dtype(
            [
                ("ts_ntp_ns", "<i8"),
                ("ts_mono_ns", "<i8"),
                ("ts_gps_ns", "<i8"),
                ("gx_dps", "<f8"),
                ("gy_dps", "<f8"),
                ("gz_dps", "<f8"),
                ("ax_g", "<f8"),
                ("ay_g", "<f8"),
                ("az_g", "<f8"),
            ]
        ),
    )
    table["ts_ntp_ns"] = t_camera
    table["ts_mono_ns"] = t_stamp
    table["ts_gps_ns"] = 0
    table["gx_dps"], table["gy_dps"], table["gz_dps"] = (
        gyro[:, 0],
        gyro[:, 1],
        gyro[:, 2],
    )
    table["ax_g"], table["ay_g"], table["az_g"] = (
        accel[:, 0],
        accel[:, 1],
        accel[:, 2],
    )
    np.savetxt(
        path,
        table,
        delimiter=",",
        header=",".join(PHONE_IMU_COLUMNS),
        comments="",
        fmt=["%d", "%d", "%d", "%.9g", "%.9g", "%.9g", "%.9g", "%.9g", "%.9g"],
    )
    return path


def _cross_correlation(reference: np.ndarray, source: np.ndarray):
    """Zero-mean full correlation and its normalization scale.

    Returns ``(raw, scale)`` where the normalized correlation is ``raw/scale``,
    or ``(None, 0)`` for degenerate input. Keeping the raw product lets a
    multi-axis fit sum correlations without recomputing them.
    """
    a = np.asarray(reference, dtype=np.float64)
    b = np.asarray(source, dtype=np.float64)
    if a.size != b.size or a.size < 8:
        return None, 0.0
    a = a - a.mean()
    b = b - b.mean()
    norm_a, norm_b = np.linalg.norm(a), np.linalg.norm(b)
    if norm_a == 0.0 or norm_b == 0.0:
        return None, 0.0
    return np.correlate(a, b, mode="full"), float(norm_a * norm_b)


def _peak_lag(
    correlation: np.ndarray, dt_s: float, max_lag_s: float
) -> tuple[float, float]:
    """(lag in seconds, peak value) with parabolic sub-sample refinement."""
    count = (correlation.size + 1) // 2
    lags = (np.arange(correlation.size) - (count - 1)) * dt_s
    correlation = np.where(np.abs(lags) <= max_lag_s, correlation, -np.inf)
    index = int(np.argmax(correlation))
    if (
        not np.isfinite(correlation[index])
        or index == 0
        or index == correlation.size - 1
    ):
        return 0.0, 0.0
    before, peak, after = (
        correlation[index - 1],
        correlation[index],
        correlation[index + 1],
    )
    denominator = before - 2.0 * peak + after
    scale = max(1.0, abs(before), abs(peak), abs(after))
    delta = (
        0.5 * (before - after) / denominator
        if np.isfinite(denominator) and abs(denominator) > 1e-12 * scale
        else 0.0
    )
    if not np.isfinite(delta):
        delta = 0.0
    lag = lags[index] + delta * dt_s
    if not np.isfinite(lag):
        return 0.0, 0.0
    return float(lag), float(peak)


def fit_clock_gyro(
    t_ref_ns: np.ndarray,
    ref_gyro: np.ndarray,
    t_src_ns: np.ndarray,
    src_gyro: np.ndarray,
    **kwargs,
) -> ClockFit:
    """Clock fit for two rigidly mounted devices with unknown rotation.

    Correlates the gyro magnitude, which is invariant under a constant
    rotation and under body-axis sign flips. The per-axis fit is only
    appropriate when both streams are known to share a frame.
    """
    return fit_clock(
        t_ref_ns,
        np.linalg.norm(np.asarray(ref_gyro), axis=1),
        t_src_ns,
        np.linalg.norm(np.asarray(src_gyro), axis=1),
        **kwargs,
    )


def fit_clock(
    t_ref_ns: np.ndarray,
    ref_signal: np.ndarray,
    t_src_ns: np.ndarray,
    src_signal: np.ndarray,
    *,
    window_s: float = 20.0,
    step_s: float | None = None,
    grid_hz: float = 200.0,
    max_lag_s: float = 0.5,
    min_window_points: int = 40,
) -> ClockFit:
    """Fit the source-to-reference affine clock model.

    Signals may be ``(N,)`` or ``(N, 3)``. Sliding windows are resampled onto
    a common uniform grid; each window yields one lag and the lags are fitted
    with a straight line over time.
    """
    t_ref_in = np.asarray(t_ref_ns)
    t_src_in = np.asarray(t_src_ns)
    if t_ref_in.size == 0 or t_src_in.size == 0:
        raise ValueError("clock fit needs non-empty reference and source streams")
    # Work relative to a local origin: float64 spacing at UTC-epoch magnitude
    # would quantize the resampling grids.
    origin_ns = min(int(t_ref_in[0]), int(t_src_in[0]))
    if np.issubdtype(t_ref_in.dtype, np.integer) and np.issubdtype(
        t_src_in.dtype, np.integer
    ):
        t_ref = (t_ref_in.astype(np.int64) - origin_ns).astype(np.float64)
        t_src = (t_src_in.astype(np.int64) - origin_ns).astype(np.float64)
    else:
        t_ref = t_ref_in.astype(np.float64) - float(origin_ns)
        t_src = t_src_in.astype(np.float64) - float(origin_ns)

    ref_values = np.atleast_2d(np.asarray(ref_signal, dtype=np.float64).T).T
    src_values = np.atleast_2d(np.asarray(src_signal, dtype=np.float64).T).T
    if ref_values.shape[1] != src_values.shape[1]:
        raise ValueError("ref and src must have the same number of columns")

    low = max(t_ref[0], t_src[0])
    high = min(t_ref[-1], t_src[-1])
    if high <= low:
        raise ValueError(
            "no numeric overlap between the streams (reference "
            f"[{t_ref[0]:.0f}, {t_ref[-1]:.0f}] ns vs source "
            f"[{t_src[0]:.0f}, {t_src[-1]:.0f}] ns) - seed the source into "
            "the reference base first"
        )
    if high - low < window_s * 1e9:
        window_s = (high - low) / 1e9 / 2.0
    if step_s is None:
        step_s = window_s / 2.0

    dt_ns = 1e9 / grid_hz
    centers: list[float] = []
    offsets: list[float] = []
    peaks: list[float] = []

    start = low
    while start + window_s * 1e9 <= high:
        w0, w1 = start, start + window_s * 1e9
        grid = np.arange(w0, w1, dt_ns)
        if grid.size >= min_window_points:
            reference = resample_vector(t_ref, ref_values, grid)
            source = resample_vector(t_src, src_values, grid)
            usable = np.isfinite(reference).all(axis=1) & np.isfinite(source).all(
                axis=1
            )
            if usable.sum() >= min_window_points:
                reference = reference[usable]
                source = source[usable]
                count = reference.shape[0]
                summed = np.zeros(2 * count - 1)
                peak = 0.0
                for axis in range(reference.shape[1]):
                    raw, scale = _cross_correlation(reference[:, axis], source[:, axis])
                    if raw is None:
                        continue
                    _, axis_peak = _peak_lag(raw / scale, dt_ns * 1e-9, max_lag_s)
                    summed += raw
                    peak = max(peak, axis_peak)
                lags = (np.arange(summed.size) - (count - 1)) * dt_ns * 1e-9
                summed = np.where(np.abs(lags) <= max_lag_s, summed, -np.inf)
                index = int(np.argmax(summed))
                if np.isfinite(summed[index]) and 0 < index < summed.size - 1:
                    before, centre, after = (
                        summed[index - 1],
                        summed[index],
                        summed[index + 1],
                    )
                    denominator = before - 2.0 * centre + after
                    scale = max(1.0, abs(before), abs(centre), abs(after))
                    delta = (
                        0.5 * (before - after) / denominator
                        if np.isfinite(denominator) and abs(denominator) > 1e-12 * scale
                        else 0.0
                    )
                    if not np.isfinite(delta):
                        delta = 0.0
                    lag = lags[index] + delta * dt_ns * 1e-9
                    if np.isfinite(lag):
                        centers.append((w0 + w1) / 2.0)
                        offsets.append(lag * 1e9)
                        peaks.append(peak)
        start += step_s * 1e9

    centers_array = np.asarray(centers)
    offsets_array = np.asarray(offsets)
    peaks_array = np.asarray(peaks)
    finite = np.isfinite(offsets_array)
    centers_array = centers_array[finite]
    offsets_array = offsets_array[finite]
    peaks_array = peaks_array[finite]
    if centers_array.size == 0:
        raise ValueError("no valid cross-correlation windows (overlap too short?)")

    if centers_array.size == 1:
        model = ClockModel(
            offset_ns=float(offsets_array[0]),
            drift=0.0,
            t0_ns=float(centers_array[0]) + origin_ns,
        )
        residuals = np.zeros(1)
    else:
        t0 = float(centers_array.mean())
        slope_ns_per_s, intercept = np.polyfit(
            (centers_array - t0) * 1e-9, offsets_array, 1
        )
        model = ClockModel(
            offset_ns=float(intercept),
            drift=float(slope_ns_per_s) * 1e-9,
            t0_ns=t0 + origin_ns,
        )
        residuals = offsets_array - (
            intercept + slope_ns_per_s * (centers_array - t0) * 1e-9
        )

    return ClockFit(
        model=model,
        window_centers_ns=centers_array,
        offsets_ns=offsets_array,
        residuals_ns=residuals,
        peak_correlations=peaks_array,
        rms_residual_ns=float(np.sqrt(np.mean(residuals**2))),
    )

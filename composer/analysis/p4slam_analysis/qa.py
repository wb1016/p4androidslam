"""Quality report: sync residuals, coverage, metadata, and GT health checks.

The report is deliberately explicit about provenance. A number that was not
measured by the firmware stays ``None`` instead of being invented, and every
condition that predicts an unusable log becomes a flag.
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from .clocks import ClockFit
from .sync import AcousticSync


def dropout_stats(ts_ns: np.ndarray) -> dict:
    """Gap statistics for an approximately uniform timestamp stream.

    The nominal spacing is the lower quartile, not the median. With periodic
    sample loss the median moves to 1.5 times the grid spacing, so a
    median-based threshold reports no gaps even when half the samples are
    missing. The lower quartile sits on the actual grid for both uniform and
    periodically lossy streams.
    """
    t = np.asarray(ts_ns, dtype=np.float64)
    steps = np.diff(t)
    if steps.size == 0:
        return {
            "samples": int(t.size),
            "median_dt_ns": 0.0,
            "nominal_dt_ns": 0.0,
            "max_dt_ns": 0.0,
            "gap_count": 0,
            "gap_total_ms": 0.0,
        }
    median = float(np.median(steps))
    nominal = float(np.percentile(steps, 25)) if steps.size >= 4 else median
    gaps = steps[steps > 1.5 * nominal] if nominal > 0 else np.array([])
    return {
        "samples": int(t.size),
        "median_dt_ns": median,
        "nominal_dt_ns": nominal,
        "max_dt_ns": float(steps.max()),
        "gap_count": int(gaps.size),
        "gap_total_ms": float(gaps.sum() / 1e6) if gaps.size else 0.0,
    }


def coverage_ns(stream_a_ns: np.ndarray, stream_b_ns: np.ndarray) -> dict:
    a = np.asarray(stream_a_ns)
    b = np.asarray(stream_b_ns)
    if a.size == 0 or b.size == 0:
        return {"overlap_start_ns": 0, "overlap_end_ns": 0, "overlap_s": 0.0}
    start = max(a[0], b[0])
    end = min(a[-1], b[-1])
    return {
        "overlap_start_ns": int(start),
        "overlap_end_ns": int(end),
        "overlap_s": float((end - start) / 1e9),
    }


def rotate_by_quat(quat_wxyz: np.ndarray, vector: np.ndarray) -> np.ndarray:
    """Rotate rows of ``vector`` by scalar-first unit quaternions."""
    w = quat_wxyz[:, :1]
    u = quat_wxyz[:, 1:]
    cross = 2.0 * np.cross(u, vector)
    return vector + w * cross + np.cross(u, cross)


def gt_error_floor(
    gt_ts_ns: np.ndarray,
    gt_quat: np.ndarray,
    *,
    accel_ts_ntp_ns: np.ndarray,
    accel_g: np.ndarray,
    gyro_ts_ntp_ns: np.ndarray,
    gyro_dps: np.ndarray,
    gyro_dps_threshold: float = 2.0,
    accel_g_tolerance: float = 0.15,
    min_static_samples: int = 50,
) -> dict:
    """Gravity-consistency floor on a ground-truth attitude stream.

    At rest the accelerometer measures specific force opposite gravity. Rotated
    into the GT world frame with a correct attitude and convention, world Z is
    within a fraction of a degree of the measured direction. A conjugated
    quaternion lands at roughly twice the device tilt away from it. The check
    needs no P4 data and no motion, only a genuinely still stretch.

    Returns ``{}`` (or a note without a verdict) when there are too few static
    samples.
    """
    gt_ts = np.asarray(gt_ts_ns, dtype=np.int64)
    quats = np.asarray(gt_quat, dtype=np.float64).reshape(-1, 4)
    accel_ts = np.asarray(accel_ts_ntp_ns, dtype=np.int64)
    accel = np.asarray(accel_g, dtype=np.float64).reshape(-1, 3)
    gyro_ts = np.asarray(gyro_ts_ntp_ns, dtype=np.int64)
    gyro = np.asarray(gyro_dps, dtype=np.float64).reshape(-1, 3)

    accel_ok = np.isfinite(accel).all(axis=1)
    gyro_ok = np.isfinite(gyro).all(axis=1)
    accel_ts, accel = accel_ts[accel_ok], accel[accel_ok]
    gyro_ts, gyro = gyro_ts[gyro_ok], gyro[gyro_ok]
    if accel_ts.size == 0 or gyro_ts.size == 0 or gt_ts.size == 0:
        return {}

    rate_magnitude = np.linalg.norm(gyro, axis=1)
    # Outside the gyro record the rate is unknown, not zero.
    rate_at_accel = np.interp(
        accel_ts.astype(np.float64),
        gyro_ts.astype(np.float64),
        rate_magnitude,
        left=np.inf,
        right=np.inf,
    )
    accel_magnitude = np.linalg.norm(accel, axis=1)
    static = (rate_at_accel < gyro_dps_threshold) & (
        np.abs(accel_magnitude - 1.0) < accel_g_tolerance
    )
    static &= (accel_ts >= gt_ts[0]) & (accel_ts <= gt_ts[-1])
    if int(static.sum()) < min_static_samples:
        return {
            "static_samples": int(static.sum()),
            "note": (
                f"fewer than {min_static_samples} static samples for a gravity check"
            ),
        }

    # Static means the attitude is nearly constant, so the nearest GT sample
    # is exact here and avoids component-wise interpolation of a rotation.
    index = np.searchsorted(gt_ts, accel_ts)
    index = np.clip(index, 0, gt_ts.size - 1)
    previous = np.clip(index - 1, 0, gt_ts.size - 1)
    index = np.where(
        np.abs(accel_ts.astype(np.float64) - gt_ts[previous])
        < np.abs(accel_ts.astype(np.float64) - gt_ts[index]),
        previous,
        index,
    )

    selected = quats[index][static]
    norm = np.linalg.norm(selected, axis=1)
    selected = selected / np.where(norm > 0, norm, 1.0)[:, None]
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
    return {
        "static_samples": int(static.sum()),
        "median_deg": float(np.median(deviation)),
        "p90_deg": float(np.percentile(deviation, 90)),
        "max_deg": float(deviation.max()),
    }


def gt_vqf_gravity_offset(
    gt_ts_ns: np.ndarray,
    gt_quat: np.ndarray,
    vqf_ts_ns: np.ndarray,
    vqf_quat: np.ndarray,
) -> dict:
    """Yaw-free gravity agreement between GT and the on-board filter.

    Compares world Z expressed in the body frame. That direction depends only
    on roll and pitch, so the filter's unobservable yaw drift cannot affect the
    result and no still segment is required.
    """
    gt = np.asarray(gt_quat, dtype=np.float64).reshape(-1, 4)
    vqf = np.asarray(vqf_quat, dtype=np.float64).reshape(-1, 4)
    gt_ts = np.asarray(gt_ts_ns, dtype=np.int64)
    vqf_ts = np.asarray(vqf_ts_ns, dtype=np.int64)
    n = min(gt.shape[0], gt_ts.size)
    if n < 10 or vqf.shape[0] < 10 or vqf_ts.size != vqf.shape[0]:
        return {}
    gt, gt_ts = gt[:n], gt_ts[:n]
    inside = (gt_ts >= vqf_ts[0]) & (gt_ts <= vqf_ts[-1])
    gt, gt_ts = gt[inside], gt_ts[inside]
    if gt.shape[0] < 10:
        return {}

    def z_axis_body(q: np.ndarray) -> np.ndarray:
        q = q / np.linalg.norm(q, axis=1, keepdims=True)
        w, x, y, z = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
        return np.column_stack(
            [
                2.0 * (x * z - w * y),
                2.0 * (y * z + w * x),
                1.0 - 2.0 * (x * x + y * y),
            ]
        )

    index = np.clip(np.searchsorted(vqf_ts, gt_ts), 0, vqf_ts.size - 1)
    previous = np.clip(index - 1, 0, vqf_ts.size - 1)
    index = np.where(
        np.abs(gt_ts.astype(np.float64) - vqf_ts[previous])
        < np.abs(gt_ts.astype(np.float64) - vqf_ts[index]),
        previous,
        index,
    )
    body_gt = z_axis_body(gt)
    body_vqf = z_axis_body(vqf[index])
    deviation = np.degrees(
        np.arccos(np.clip(np.einsum("ij,ij->i", body_gt, body_vqf), -1.0, 1.0))
    )
    first_10s = int(min(deviation.size, 10 * 240))
    return {
        "samples": int(deviation.size),
        "median_deg": float(np.median(deviation)),
        "p90_deg": float(np.percentile(deviation, 90)),
        "first_10s_deg": (
            float(np.median(deviation[:first_10s])) if first_10s else None
        ),
    }


def watch_p4_meta(p4_meta: dict | None) -> dict | None:
    """Compact, provenance-preserving view of the firmware's own metadata."""
    if not p4_meta:
        return None
    records = p4_meta.get("raw_records")
    records = int(records) if records is not None else None
    dropped = p4_meta.get("queue_dropped")
    dropped = int(dropped) if dropped is not None else None
    total = (records or 0) + (dropped or 0)
    watch = {
        "raw_records": records,
        "queue_dropped": dropped,
        "queue_drop_fraction": (
            round(dropped / total, 4)
            if records is not None and dropped is not None and total
            else None
        ),
        "fifo_overflows": p4_meta.get("fifo_overflows"),
        "measured_rate_hz": p4_meta.get("measured_rate_hz"),
        "rate_source": p4_meta.get("rate_source"),
        "sample_period_ns": p4_meta.get("sample_period_ns"),
        "grid_backward_clamped": p4_meta.get("grid_backward_clamped"),
        "write_failed": p4_meta.get("write_failed"),
        "write_errors": p4_meta.get("write_errors"),
        "max_sync_ms": p4_meta.get("max_sync_ms"),
        "time_base": p4_meta.get("time_base"),
        "morse_rx": p4_meta.get("morse_rx"),
    }
    sd = p4_meta.get("sd")
    if isinstance(sd, dict):
        watch["sd"] = {
            "slot": sd.get("slot"),
            "bus": sd.get("bus"),
            "width": sd.get("width"),
            "freq_khz": sd.get("freq_khz"),
            "mount_attempt": sd.get("mount_attempt"),
            "card": sd.get("card"),
            "serial": sd.get("serial"),
            "capacity_bytes": sd.get("capacity_bytes"),
        }
    ntp = p4_meta.get("ntp")
    if isinstance(ntp, dict):
        watch["ntp"] = {
            "state": ntp.get("state"),
            "synced": ntp.get("synced"),
            "utc_valid": ntp.get("utc_valid"),
            "server": ntp.get("server"),
            "offset_ns": ntp.get("offset_ns"),
            "rtt_ns": ntp.get("rtt_ns"),
            "samples": ntp.get("samples"),
            "attempts": ntp.get("attempts"),
            "failures": ntp.get("failures"),
            "last_sync_utc_ns": ntp.get("last_sync_utc_ns"),
        }
    calibration = p4_meta.get("calibration")
    if isinstance(calibration, dict):
        status = str(calibration.get("status") or "")
        applied = bool(calibration.get("applied"))
        if status.startswith("stored:"):
            origin = "stored"
        elif status.startswith("zero:") or not applied:
            origin = "none"
        else:
            origin = "fresh"
        watch["calibration"] = {
            "status": status or None,
            "applied": applied,
            "origin": origin,
            "accel_bias_g": calibration.get("accel_bias_g"),
            "gyro_bias_dps": calibration.get("gyro_bias_dps"),
        }
    return watch


def qa_report(
    *,
    clock_fit: ClockFit | None = None,
    clock_offset_ns: float | None = None,
    acoustic: AcousticSync | None = None,
    streams: dict[str, np.ndarray] | None = None,
    time_quality: dict | None = None,
    p4_meta: dict | None = None,
    video_integrity: dict | None = None,
    acceptance: dict | None = None,
    gt_floor: dict | None = None,
    vio_calib: dict | None = None,
    deviation_flag_deg: float = 2.0,
    acoustic_offset_sign: float = -1.0,
    acoustic_flag_ns: float = 20e6,
) -> dict:
    report: dict = {"flags": []}
    watch = watch_p4_meta(p4_meta)
    if watch:
        report["p4_meta"] = watch
        drop_fraction = watch["queue_drop_fraction"]
        if drop_fraction is not None and drop_fraction > 0.01:
            report["flags"].append(
                f"P4 dropped {drop_fraction * 100:.1f}% of its samples to a "
                "full queue - consumer stall or throughput problem"
            )
        if watch.get("write_failed") or int(watch.get("write_errors", 0) or 0) > 0:
            report["flags"].append(
                "P4 reported SD write failures "
                f"({watch.get('write_errors')} failing calls) - the log is "
                "short or partial; check the card with sdtest before reuse"
            )
        if int(watch.get("grid_backward_clamped", 0) or 0) > 0:
            report["flags"].append(
                f"P4 clamped {watch['grid_backward_clamped']} backward "
                "re-anchors - the measured sample period disagrees with the "
                "grid"
            )
        rate_source = str(watch.get("rate_source") or "")
        if rate_source.startswith("unavailable"):
            report["flags"].append(
                "P4 sample-period measurement failed - the grid used the "
                "nominal period; inspect the firmware log"
            )
        if "cross-check disagreed" in rate_source or "unconfirmed" in rate_source:
            report["flags"].append(
                "P4 sample-period cross-check did not confirm the clock "
                f"policy (rate_source: {rate_source}, sample_period_ns: "
                f"{watch.get('sample_period_ns')}) - verify the clock output "
                "and the acoustic-versus-fit residual"
            )
        if watch.get("raw_records") == 0:
            report["flags"].append(
                "P4 session recorded 0 samples - the IMU reader produced "
                "nothing for the whole session"
            )
        calibration = watch.get("calibration")
        if calibration and calibration["origin"] == "none":
            status = calibration["status"] or "no status"
            report["flags"].append(
                "P4 recorded RAW (uncalibrated) samples - calibration not "
                f"applied ({status}); bias-sensitive numbers include the "
                "zero-rate offset"
            )
    if video_integrity:
        report["video_integrity"] = video_integrity
        if video_integrity.get("error"):
            report["flags"].append(
                f"video integrity scan failed: {video_integrity['error']}"
            )
        elif not video_integrity.get("ok", True):
            report["flags"].append(
                "video carries encoder artifacts - "
                f"{video_integrity.get('green_fraction', 0) * 100:.1f}% green, "
                f"{video_integrity.get('black_fraction', 0) * 100:.1f}% black "
                f"(first bad frame {video_integrity.get('first_bad_frame')}); "
                "do not use for VIO or calibration"
            )
    if acceptance:
        report["acceptance"] = acceptance
        if not acceptance.get("ok", True):
            reasons = "; ".join(acceptance.get("reasons", []))
            report["flags"].append(
                f"session failed an acceptance gate but was allowed: {reasons}"
            )
        position_reasons = acceptance.get("position_reasons") or []
        if position_reasons and acceptance.get("position_policy", "flag") == "flag":
            report["flags"].append(
                "GT position diverged but did not reject an orientation GT "
                f"(position_policy=flag): {'; '.join(position_reasons)}"
            )
    if vio_calib:
        report["vio_calib"] = {
            "t_ci_norm_m": vio_calib.get("t_ci_norm_m"),
            "q_ci_from_seed_deg": vio_calib.get("q_ci_from_seed_deg"),
            "td_s": vio_calib.get("td_s"),
        }
        for warning in vio_calib.get("warnings") or []:
            report["flags"].append(f"VIO online calibration implausible: {warning}")
    if time_quality:
        report["p4_time_quality"] = time_quality
        jumps = int(time_quality.get("backward_jumps", 0))
        if jumps:
            naive = time_quality.get("naive_rate_hz", 0.0)
            report["flags"].append(
                f"P4 log re-anchored its timestamp grid backwards {jumps}x "
                f"({time_quality.get('duplicated_coverage_s', 0.0):.3f} s of "
                "coverage written twice, "
                f"{time_quality.get('dropped_records', 0)} records dropped at "
                f"ingest); the records-over-span rate reads {naive:.0f} Hz and "
                "is inflated by the overlap - use effective_rate_hz"
            )
        stamp_rate = float(time_quality.get("stamp_rate_hz", 0.0) or 0.0)
        effective = float(time_quality.get("effective_rate_hz", 0.0) or 0.0)
        if stamp_rate and effective and effective < 0.8 * stamp_rate:
            report["flags"].append(
                f"P4 log delivers {effective:.0f} Hz over its {stamp_rate:.0f} "
                "Hz stamp grid - samples missing or stamps stretched"
            )
    if clock_fit is not None:
        offset = (
            clock_fit.model.offset_ns
            if clock_offset_ns is None
            else float(clock_offset_ns)
        )
        report["clock"] = {
            "offset_ns": offset,
            "drift_ppm": clock_fit.model.drift * 1e6,
            "rms_residual_ns": clock_fit.rms_residual_ns,
            "windows": int(clock_fit.window_centers_ns.size),
        }
        if clock_fit.rms_residual_ns > 2e6:
            report["flags"].append(
                "clock-fit residual exceeds 2 ms - inspect the windows"
            )
    if acoustic is not None:
        report["acoustic"] = {
            "offset_start_ns": acoustic.offset_start_ns,
            "offset_end_ns": acoustic.offset_end_ns,
            "drift_ppm": acoustic.drift_ppm,
            "ties": [tie.name for tie in acoustic.ties],
        }
    if clock_fit is not None and acoustic is not None:
        offset = (
            clock_fit.model.offset_ns
            if clock_offset_ns is None
            else float(clock_offset_ns)
        )
        delta = abs(offset - acoustic_offset_sign * acoustic.offset_ns)
        report["clock_vs_acoustic_offset_ns"] = float(delta)
        if delta > acoustic_flag_ns:
            report["flags"].append(
                f"gyro-fit and acoustic offsets disagree by {delta / 1e6:.1f} ms"
            )
    if streams:
        report["streams"] = {name: dropout_stats(t) for name, t in streams.items()}
        names = list(streams)
        if len(names) >= 2:
            report["coverage"] = coverage_ns(streams[names[0]], streams[names[1]])
    if gt_floor:
        report["gt_error_floor"] = gt_floor
        if "median_deg" in gt_floor:
            median = gt_floor["median_deg"]
            if median > deviation_flag_deg:
                report["flags"].append(
                    f"GT error floor {median:.1f} deg > "
                    f"{deviation_flag_deg} deg - check the GT quaternion "
                    "convention and attitude"
                )
    if not report["flags"]:
        report["flags"].append("ok")
    return report


def write_report(report: dict, path: Path) -> Path:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(report, indent=2))
    return path

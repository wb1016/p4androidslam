import json

import numpy as np

from p4slam_analysis import clocks, qa, sync
from p4slam_analysis.resample import quat_conj


def _fit(offset_ns=0.0):
    return clocks.ClockFit(
        model=clocks.ClockModel(offset_ns=offset_ns),
        window_centers_ns=np.zeros(3),
        offsets_ns=np.zeros(3),
        residuals_ns=np.zeros(3),
        peak_correlations=np.ones(3),
        rms_residual_ns=0.0,
    )


def test_offset_crosscheck_ok_and_flagged():
    acoustic = sync.AcousticSync(50_000_000.0, 50_000_000.0, 0.0, [])
    report = qa.qa_report(
        clock_fit=_fit(-50_000_000.0), acoustic=acoustic, clock_offset_ns=-50_000_000.0
    )
    assert report["flags"] == ["ok"]
    assert report["clock_vs_acoustic_offset_ns"] < 1e6
    report = qa.qa_report(clock_fit=_fit(0.0), acoustic=acoustic, clock_offset_ns=0.0)
    assert any("disagree" in flag for flag in report["flags"])


def test_dropout_stats_detects_periodic_loss():
    dt = np.tile(np.array([1_000_000, 2_000_000], dtype=np.int64), 100)
    t = np.concatenate([[0], np.cumsum(dt)]).astype(np.int64)
    stats = qa.dropout_stats(t)
    assert stats["gap_count"] >= 80
    assert stats["gap_total_ms"] > 100
    uniform = np.arange(0, 1_000_000_000, 625_000, dtype=np.int64)
    assert qa.dropout_stats(uniform)["gap_count"] == 0


def _gravity_data(*, tilt_deg=10.0, static_rows=500, moving_tail=0):
    t = np.arange(0, (static_rows + moving_tail) * 5_000_000, 5_000_000, dtype=np.int64)
    angle = np.radians(tilt_deg)
    q = np.array([np.cos(angle / 2), np.sin(angle / 2), 0.0, 0.0])
    gt_q = np.tile(q, (t.size, 1))
    world_up = np.tile([0.0, 0.0, 1.0], (t.size, 1))
    body_up = qa.rotate_by_quat(np.tile(quat_conj(q), (t.size, 1)), world_up)
    gyro = np.zeros((t.size, 3))
    if moving_tail:
        gyro[-moving_tail:] = [30.0, 0.0, 0.0]
    return t, gt_q, body_up, gyro


def test_gt_error_floor_accepts_correct_and_flags_conjugated():
    t, gt_q, accel, gyro = _gravity_data()
    floor = qa.gt_error_floor(
        t, gt_q, accel_ts_ntp_ns=t, accel_g=accel, gyro_ts_ntp_ns=t, gyro_dps=gyro
    )
    assert floor["static_samples"] > 100
    assert floor["median_deg"] < 0.5
    conjugated = qa.gt_error_floor(
        t,
        np.tile(quat_conj(gt_q[0]), (t.size, 1)),
        accel_ts_ntp_ns=t,
        accel_g=accel,
        gyro_ts_ntp_ns=t,
        gyro_dps=gyro,
    )
    assert conjugated["median_deg"] > 10.0
    report = qa.qa_report(gt_floor=conjugated)
    assert any("error floor" in flag for flag in report["flags"])


def test_gt_error_floor_partial_static_and_inconclusive():
    t, gt_q, accel, gyro = _gravity_data(static_rows=100, moving_tail=100)
    floor = qa.gt_error_floor(
        t, gt_q, accel_ts_ntp_ns=t, accel_g=accel, gyro_ts_ntp_ns=t, gyro_dps=gyro
    )
    assert 0 < floor["static_samples"] < t.size
    assert floor["median_deg"] < 0.5

    t, gt_q, accel, gyro = _gravity_data(static_rows=10)
    floor = qa.gt_error_floor(
        t, gt_q, accel_ts_ntp_ns=t, accel_g=accel, gyro_ts_ntp_ns=t, gyro_dps=gyro
    )
    assert floor["static_samples"] == 10
    assert "median_deg" not in floor
    assert qa.qa_report(gt_floor=floor)["flags"] == ["ok"]


def test_gt_vqf_gravity_offset_is_yaw_free():
    t = np.arange(0, 10_000_000_000, 10_000_000, dtype=np.int64)
    angle = np.radians(20.0)
    tilt = np.array([np.cos(angle / 2), np.sin(angle / 2), 0.0, 0.0])
    gt = np.tile(tilt, (t.size, 1))
    yaw = np.radians(70.0)
    yaw_q = np.array([np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)])
    from p4slam_analysis.resample import quat_mul

    vqf = np.array([quat_mul(yaw_q, q) for q in gt])
    offset = qa.gt_vqf_gravity_offset(t, gt, t, vqf)
    assert offset["samples"] == t.size
    assert offset["median_deg"] < 1e-6


def test_time_quality_flags_backward_grid():
    quality = {
        "backward_jumps": 1,
        "duplicated_coverage_s": 0.024,
        "dropped_records": 40,
        "naive_rate_hz": 1790.0,
        "stamp_rate_hz": 1600.0,
        "effective_rate_hz": 1600.0,
        "input_monotonic": False,
    }
    report = qa.qa_report(time_quality=quality)
    assert report["p4_time_quality"]["backward_jumps"] == 1
    flag = [f for f in report["flags"] if "backwards" in f]
    assert flag and "0.024 s of coverage" in flag[0]
    healthy = dict(
        quality,
        backward_jumps=0,
        duplicated_coverage_s=0.0,
        dropped_records=0,
        input_monotonic=True,
    )
    assert qa.qa_report(time_quality=healthy)["flags"] == ["ok"]


def test_delivery_below_stamp_grid_is_flagged():
    quality = {
        "backward_jumps": 0,
        "duplicated_coverage_s": 0.0,
        "dropped_records": 0,
        "naive_rate_hz": 1600.0,
        "stamp_rate_hz": 1600.0,
        "effective_rate_hz": 155.0,
        "input_monotonic": True,
    }
    report = qa.qa_report(time_quality=quality)
    assert any("delivers 155 Hz" in flag for flag in report["flags"])


def test_p4_meta_watch_flags_starved_pipeline_and_empty_session():
    meta = {
        "raw_records": 52178,
        "queue_dropped": 426766,
        "fifo_overflows": 12,
        "grid_backward_clamped": 699,
        "measured_rate_hz": 1599.0,
        "rate_source": "unavailable (period measurement failed)",
        "sample_period_ns": 629963,
    }
    watch = qa.watch_p4_meta(meta)
    assert watch["queue_drop_fraction"] == round(426766 / 478944, 4)
    report = qa.qa_report(p4_meta=meta)
    assert report["p4_meta"]["grid_backward_clamped"] == 699
    text = " ".join(report["flags"])
    assert "89.1%" in text
    assert "699 backward" in text
    assert "measurement failed" in text

    empty = {"raw_records": 0, "queue_dropped": 0, "rate_source": "unavailable"}
    assert "0 samples" in " ".join(qa.qa_report(p4_meta=empty)["flags"])


def test_p4_meta_write_failures_and_healthy(monkeypatch):
    failing = {
        "raw_records": 100,
        "queue_dropped": 0,
        "rate_source": "measured:confirmed",
        "write_failed": True,
        "write_errors": 37,
        "grid_backward_clamped": 0,
        "sample_period_ns": 625000,
    }
    report = qa.qa_report(p4_meta=failing)
    assert "SD write failures" in " ".join(report["flags"])
    assert report["p4_meta"]["write_failed"] is True

    healthy = {
        "raw_records": 16000,
        "queue_dropped": 0,
        "rate_source": "measured:confirmed",
        "write_failed": False,
        "write_errors": 0,
        "grid_backward_clamped": 0,
        "sample_period_ns": 625000,
        "measured_rate_hz": 1600.0,
    }
    assert qa.qa_report(p4_meta=healthy)["flags"] == ["ok"]
    assert qa.watch_p4_meta(None) is None


def test_p4_meta_keeps_sd_ntp_and_calibration_provenance():
    sd = {
        "slot": 1,
        "bus": "matrix",
        "width": 4,
        "freq_khz": 4000,
        "mount_attempt": 2,
        "card": "CARD",
        "serial": 7,
        "capacity_bytes": 1000,
    }
    ntp = {
        "state": "ok",
        "synced": True,
        "utc_valid": True,
        "server": "pool.ntp.org",
        "offset_ns": 123456,
        "rtt_ns": 4_567_000,
        "samples": 4,
        "attempts": 1,
        "failures": 0,
        "last_sync_utc_ns": 99,
    }
    meta = {
        "raw_records": 10,
        "queue_dropped": 0,
        "rate_source": "measured:confirmed",
        "sd": sd,
        "ntp": ntp,
        "time_base": "utc",
        "calibration": {
            "status": "fresh:ok",
            "applied": True,
            "accel_bias_g": [0, 0, 0],
            "gyro_bias_dps": [0, 0, 0],
        },
    }
    watch = qa.watch_p4_meta(meta)
    assert watch["sd"] == sd
    assert watch["ntp"]["synced"] is True
    assert watch["time_base"] == "utc"
    assert watch["calibration"]["origin"] == "fresh"
    assert qa.qa_report(p4_meta=meta)["flags"] == ["ok"]

    raw = dict(meta, calibration={"status": "zero:not-run", "applied": False})
    watch = qa.watch_p4_meta(raw)
    assert watch["calibration"]["origin"] == "none"
    assert "RAW (uncalibrated)" in " ".join(qa.qa_report(p4_meta=raw)["flags"])


def test_write_report_roundtrip(tmp_path):
    path = qa.write_report({"flags": ["ok"]}, tmp_path / "qa.json")
    assert json.loads(path.read_text()) == {"flags": ["ok"]}

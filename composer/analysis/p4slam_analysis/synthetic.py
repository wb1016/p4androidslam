"""Synthetic session generator for tests and the hardware-free quick start.

The generated session contains a phone log, P4 raw and fused logs, and both
metadata documents. The P4 clock is deliberately offset and drifting with
respect to the phone, so the clock-alignment stage has something real to
recover. No video is written by default: the file is large and the pipeline
can run a clock-only cut without it. A VIO stub or a real recording can supply
the camera half for an end-to-end run.
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from . import session

DEFAULT_START_NS = 1_700_000_000_000_000_000
DEFAULT_NAME = "synthetic_ICM-45686"


def gyro_signal(t_ns: np.ndarray, seed: int = 1) -> np.ndarray:
    """Deterministic multi-tone body rate shared by both devices."""
    rng = np.random.default_rng(seed)
    seconds = t_ns * 1e-9
    out = np.zeros((t_ns.size, 3))
    for axis in range(3):
        for frequency in (0.23, 0.7, 1.3, 2.1, 3.7, 5.9, 8.3):
            out[:, axis] += rng.uniform(0.3, 1.0) * np.sin(
                2 * np.pi * frequency * seconds + rng.uniform(0, 2 * np.pi)
            )
    return out


def generate_session(
    out_root,
    *,
    name: str = DEFAULT_NAME,
    duration_s: float = 30.0,
    odr_hz: int = 1600,
    phone_hz: float = 200.0,
    start_ns: int = DEFAULT_START_NS,
    p4_offset_ns: int = 75_000_000,
    p4_drift: float = 20e-6,
    p4_boot_ns: int = 0,
    imu_name: str = "ICM-45686",
) -> Path:
    """Write a complete session directory and return its path.

    ``p4_offset_ns`` makes the P4 stamps read that much later than the true
    UTC time of the sample. ``p4_drift`` is the proportional rate error.
    ``p4_boot_ns`` shifts the written P4 stamps into a boot-relative base; the
    metadata ties still link the two clocks, which exercises the coarse-seed
    path used by a recorder without a UTC fix.
    """
    root = Path(out_root) / name
    phone_dir = root / "phone"
    p4_dir = root / "p4"
    composer_dir = root / "composer"
    for directory in (phone_dir, p4_dir, composer_dir):
        directory.mkdir(parents=True, exist_ok=True)

    # Phone: interleaved gyro-only and accel-only rows at phone_hz.
    period_phone_ns = int(round(1e9 / phone_hz))
    phone_ts = start_ns + np.arange(
        0, int(duration_s * 1e9), period_phone_ns, dtype=np.int64
    )
    phone_gyro = gyro_signal(phone_ts)
    with (phone_dir / "imu_raw.csv").open("w") as handle:
        handle.write(",".join(session.PHONE_IMU_COLUMNS) + "\n")
        for stamp, rate in zip(phone_ts, phone_gyro):
            mono = int(stamp) - start_ns
            handle.write(
                f"{int(stamp)},{mono},0,{rate[0]:.9g},{rate[1]:.9g},{rate[2]:.9g},,,\n"
            )
            handle.write(f"{int(stamp)},{mono},0,,,,0,0,1\n")

    # P4: sample stamps on the recorder clock; the motion is evaluated at the
    # true UTC time of each sample.
    period_p4_ns = int(round(1e9 / odr_hz))
    nominal = start_ns + np.arange(
        0, int(duration_s * 1e9), period_p4_ns, dtype=np.int64
    )
    true_time = (nominal + p4_offset_ns + p4_drift * (nominal - start_ns)).astype(
        np.int64
    )
    p4_gyro = gyro_signal(true_time)
    written = nominal + p4_boot_ns

    raw = np.zeros(written.size, dtype=session.RAW_RECORD_DTYPE)
    raw["seq"] = np.arange(written.size)
    raw["ts_ns"] = written
    raw["gyro_dps"] = p4_gyro
    raw["accel_g"] = (0.0, 0.0, 1.0)
    raw["temp_c"] = 25.0
    session.write_bin(
        p4_dir / "imu_raw.bin",
        raw,
        magic=session.RAW_MAGIC,
        start_ns=int(written[0]),
        boundary_ns=int(written[0]),
        odr_hz=odr_hz,
        time_base=1,
        imu_name=imu_name,
        clock_source="clkin-32k",
        fw_version="synthetic",
    )

    fused_source = written[::10]
    fused = np.zeros(fused_source.size, dtype=session.FUSED_RECORD_DTYPE)
    fused["seq"] = np.arange(fused_source.size)
    fused["ts_ns"] = fused_source
    fused["quat"] = (1.0, 0.0, 0.0, 0.0)
    session.write_bin(
        p4_dir / "vqf_fused.bin",
        fused,
        magic=session.FUSED_MAGIC,
        start_ns=int(written[0]),
        boundary_ns=int(written[0]),
        odr_hz=max(1, odr_hz // 10),
        time_base=1,
        imu_name=imu_name,
        clock_source="clkin-32k",
        fw_version="synthetic",
    )

    # Acoustic exchange at the start and stop ends. Event times below are true
    # UTC; the P4 copies are converted to its own clock, including the
    # boot-relative shift when one is requested.
    s_emit = start_ns + 500_000_000
    s_ack_true = s_emit + 2_000_000_000
    e_emit = start_ns + int((duration_s - 2.0) * 1e9)
    e_ack_true = e_emit + 2_000_000_000
    s_onset = s_emit - p4_offset_ns + p4_boot_ns
    s_ack_emit = s_ack_true - p4_offset_ns + p4_boot_ns
    e_onset = e_emit - p4_offset_ns + p4_boot_ns
    e_ack_emit = e_ack_true - p4_offset_ns + p4_boot_ns
    start_boundary = s_emit + 4_000_000_000

    (phone_dir / "meta.json").write_text(
        json.dumps(
            {
                "format": "phone-session-v0",
                "device": "phone",
                "handshake_ok": True,
                "ntp_ok": True,
                "camera_config": "1280x720@240",
                "stabilization": "off",
                "preview": "stream0",
                "s_attempts": 1,
                "s_emit_utc_ns": int(s_emit),
                "s_emit_mono_ns": int(s_emit - start_ns),
                "s_ack_recv_utc_ns": int(s_ack_true),
                "s_ack_recv_mono_ns": int(s_ack_true - start_ns),
                "start_boundary_utc_ns": int(start_boundary),
                "start_boundary_mono_ns": int(start_boundary - start_ns),
                "start_boundary_lateness_ms": 0,
                "e_attempts": 1,
                "e_emit_utc_ns": int(e_emit),
                "e_emit_mono_ns": int(e_emit - start_ns),
                "e_ack_recv_utc_ns": int(e_ack_true),
                "e_ack_recv_mono_ns": int(e_ack_true - start_ns),
                "video_start_utc_ns": int(start_boundary),
                "video_start_mono_ns": int(start_boundary - start_ns),
                "video_end_utc_ns": int(start_boundary + duration_s * 1e9),
                "imu_start_utc_ns": int(phone_ts[0]),
                "imu_end_utc_ns": int(phone_ts[-1]),
                "imu_gyro_rows": int(phone_ts.size),
                "imu_accel_rows": int(phone_ts.size),
                "imu_io_errors": 0,
                "ntp_offset_ms": 3.0,
                "ntp_rtt_ms": 12.0,
                "s_ack_attempt": 1,
                "e_ack_attempt": 1,
                "abort_reason": None,
                "morse_rx": {},
                "audio_effects": "off",
            },
            indent=2,
        )
    )

    (p4_dir / "meta.json").write_text(
        json.dumps(
            {
                "format": "imu_raw.bin-v1",
                "fused_format": "vqf_fused.bin-v1",
                "fw_version": "synthetic",
                "imu": imu_name,
                "clock_source": "clkin-32k",
                "sd": {
                    "slot": 1,
                    "bus": "matrix",
                    "width": 4,
                    "freq_khz": 4000,
                    "mount_attempt": 1,
                    "card": "SYNTH",
                    "serial": 1,
                    "capacity_bytes": 1 << 30,
                },
                "calibration": {
                    "status": "fresh:ok",
                    "applied": True,
                    "accel_bias_g": [0.0, 0.0, 0.0],
                    "gyro_bias_dps": [0.0, 0.0, 0.0],
                },
                "odr_hz": odr_hz,
                "measured_rate_hz": float(odr_hz),
                "rate_source": "measured:confirmed",
                "sample_period_ns": period_p4_ns,
                "measured_period_ns": period_p4_ns,
                "grid_span_ns": int(written[-1] - written[0]),
                "time_base": "monotonic" if p4_boot_ns else "utc",
                "ntp": {
                    "state": "disabled",
                    "detail": "synthetic",
                    "enabled": False,
                    "wifi_connected": False,
                    "synced": False,
                    "utc_valid": False,
                    "server": "",
                    "offset_ns": 0,
                    "rtt_ns": 0,
                    "samples": 0,
                    "attempts": 0,
                    "failures": 0,
                    "last_sync_utc_ns": 0,
                },
                "start_boundary_ns": int(start_boundary - p4_offset_ns + p4_boot_ns),
                "s_onset_ns": int(s_onset),
                "s_ack_emit_ns": int(s_ack_emit),
                "e_onset_ns": int(e_onset),
                "e_ack_emit_ns": int(e_ack_emit),
                "raw_records": int(written.size),
                "fused_records": int(fused_source.size),
                "queue_dropped": 0,
                "fifo_overflows": 0,
                "grid_backward_clamped": 0,
                "write_failed": False,
                "write_errors": 0,
                "max_sync_ms": 1.0,
                "morse_rx": {},
                "finalized": True,
            },
            indent=2,
        )
    )
    return root

from pathlib import Path

import numpy as np
import pytest

from p4slam_analysis.cli import static_init_sim

ANALYSIS = Path(__file__).resolve().parents[1]
POLICY = ANALYSIS.parent / "src" / "rvio2" / "static_init.h"
HEADER = "ts_ntp_ns,ts_mono_ns,ts_gps_ns,gx_dps,gy_dps,gz_dps,ax_g,ay_g,az_g\n"
FPS = 240.0
G = 9.81


def _write_stream(path, seconds, gyro, accel, rate_hz=1600.0, t0_ns=1_000_000_000):
    n = int(seconds * rate_hz)
    t = t0_ns + (np.arange(n) / rate_hz * 1e9).astype(np.int64)
    g = np.broadcast_to(np.asarray(gyro, dtype=float), (n, 3))
    a = np.broadcast_to(np.asarray(accel, dtype=float), (n, 3))
    with path.open("w") as handle:
        handle.write(HEADER)
        for index in range(n):
            handle.write(
                f"{t[index]},{t[index]},0,{g[index, 0]},"
                f"{g[index, 1]},{g[index, 2]},{a[index, 0]},"
                f"{a[index, 1]},{a[index, 2]}\n"
            )


def _replay(path, **overrides):
    options = dict(
        fps=FPS,
        gravity=G,
        max_rot_deg=1.0,
        max_rate_dps=1.0,
        max_accel_dev_ms2=1.0,
        timeout_s=5.0,
    )
    options.update(overrides)
    return static_init_sim.replay(path, **options)


def test_policy_header_parses():
    policy = static_init_sim.load_policy(POLICY)
    assert policy["max_window_rotation_deg"] == pytest.approx(1.0)
    assert policy["max_mean_rate_dps"] == pytest.approx(1.0)
    assert policy["max_accel_deviation"] > 0
    assert policy["timeout_s"] > 0


def test_policy_header_rejects_unparseable(tmp_path):
    bad = tmp_path / "static_init.h"
    bad.write_text("struct { float unrelated = 1.0f; };\n")
    with pytest.raises(ValueError, match="missing"):
        static_init_sim.load_policy(bad)


def test_interval_screen_passes_but_window_refuses(tmp_path):
    path = tmp_path / "moving.csv"
    _write_stream(path, 4.0, (50.0, 0.0, 0.0), (0.0, 0.0, 1.0))
    out = _replay(path, timeout_s=2.0)
    assert out["verdict"] == "commit-unverified"
    assert out["window_rot_deg"] > 1.0 or out["mean_rate_dps"] > 1.0


def test_still_stretch_after_motion_commits(tmp_path):
    path = tmp_path / "move_then_rest.csv"
    with path.open("w") as handle:
        handle.write(HEADER)
        t0, rate_hz = 1_000_000_000, 1600.0
        for index in range(int(4.0 * rate_hz)):
            t = t0 + int(index / rate_hz * 1e9)
            moving = t < t0 + int(1.0 * 1e9)
            g = (40.0, 12.0, 0.0) if moving else (0.2, 0.1, 0.05)
            a = (0.25, 0.0, 1.0) if moving else (0.0, 0.0, 1.0)
            handle.write(f"{t},{t},0,{g[0]},{g[1]},{g[2]},{a[0]},{a[1]},{a[2]}\n")
    out = _replay(path)
    assert out["verdict"] == "commit", out
    assert out["mean_rate_dps"] < 1.0
    assert out["window_rot_deg"] < 1.0
    assert 1.4 <= out["t_video_s"] <= 1.8


def test_commit_requires_full_minimum_window(tmp_path):
    path = tmp_path / "too_short.csv"
    _write_stream(path, 0.3, (0.0, 0.0, 0.0), (0.0, 0.0, 1.0))
    assert _replay(path)["verdict"] == "no-decision"

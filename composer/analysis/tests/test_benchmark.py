import numpy as np

from p4slam_analysis import benchmark
from p4slam_analysis.resample import quat_mul


def _quat_z(deg):
    angle = np.radians(deg)
    return np.array([np.cos(angle / 2), 0.0, 0.0, np.sin(angle / 2)])


def test_roll_pitch_yaw():
    assert np.allclose(
        benchmark.roll_pitch_yaw_deg(_quat_z(90.0)), [[0.0, 0.0, 90.0]], atol=1e-6
    )


def test_yaw_drift_across_wrap():
    t = np.arange(0, 120_000_000_000, 10_000_000, dtype=np.int64)
    yaw_deg = 170.0 + 5.0 * (t / 60e9)
    q = np.array([_quat_z(value) for value in yaw_deg])
    ref = np.tile([1.0, 0.0, 0.0, 0.0], (t.size, 1))
    assert abs(benchmark.yaw_drift_deg_per_min(t, q, ref) - 5.0) < 1e-3
    q_neg = np.array([_quat_z(-value) for value in yaw_deg])
    assert abs(benchmark.yaw_drift_deg_per_min(t, q_neg, ref) + 5.0) < 1e-3


def test_relative_error_zero_for_common_rotation():
    t = np.arange(0, 10_000_000_000, 4_166_667, dtype=np.int64)
    base = np.array([_quat_z(value) for value in np.linspace(0, 80, t.size)])
    common = _quat_z(37.0)
    rotated = np.array([quat_mul(common, q) for q in base])
    errors = benchmark.relative_error_deg(rotated, base, t, window_s=0.5)
    assert errors.size > 0
    assert np.max(errors) < 1e-4


def test_compare_reports_yaw_drift():
    t = np.arange(0, 60_000_000_000, 1_000_000, dtype=np.int64)
    ref = np.tile([1.0, 0.0, 0.0, 0.0], (t.size, 1))
    yaw = 2.0 * (t / 60e9)
    est = np.array([_quat_z(value) for value in yaw])
    report = benchmark.compare(est, ref, t)
    assert report["n_samples"] == t.size
    assert abs(report["yaw_drift_deg_per_min"] - 2.0) < 0.05
    assert "geodesic_abs_deg" in report

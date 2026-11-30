import numpy as np

from p4slam_analysis import align, resample


def _quat_z(angle_rad):
    return np.array([np.cos(angle_rad / 2), 0.0, 0.0, np.sin(angle_rad / 2)])


def _quat_axis(axis, angle_rad):
    axis = np.asarray(axis, dtype=np.float64)
    axis = axis / np.linalg.norm(axis)
    return np.concatenate([[np.cos(angle_rad / 2)], np.sin(angle_rad / 2) * axis])


def test_quat_matrix_roundtrip():
    rng = np.random.default_rng(4)
    for _ in range(20):
        q = rng.normal(size=4)
        q /= np.linalg.norm(q)
        back = align.mat_to_quat(align.quat_to_mat(q))
        assert align.geodesic_error_deg(q, back) < 1e-4


def test_recovers_extrinsic_exactly():
    rng = np.random.default_rng(2)
    n = 400
    q_a = rng.normal(size=(n, 4))
    q_a /= np.linalg.norm(q_a, axis=1, keepdims=True)
    q_x = _quat_axis([0.2, -0.5, 0.9], np.radians(23))
    q_y = _quat_z(np.radians(71))
    q_b = resample.quat_mul(resample.quat_mul(q_y, q_a), np.tile(q_x, (n, 1)))
    x_est, y_est = align.estimate_extrinsic(q_a, q_b)
    assert align.geodesic_error_deg(q_x, x_est) < 0.05
    assert align.geodesic_error_deg(q_y, y_est) < 0.05


def test_recovers_extrinsic_with_noise():
    rng = np.random.default_rng(3)
    n = 800
    q_a = rng.normal(size=(n, 4))
    q_a /= np.linalg.norm(q_a, axis=1, keepdims=True)
    q_x = _quat_axis([-0.4, 0.3, 0.8], np.radians(35))
    q_y = _quat_z(np.radians(110))
    q_b = resample.quat_mul(resample.quat_mul(q_y, q_a), np.tile(q_x, (n, 1)))
    q_b += rng.normal(scale=2e-4, size=q_b.shape)
    q_b /= np.linalg.norm(q_b, axis=1, keepdims=True)
    x_est, _ = align.estimate_extrinsic(q_a, q_b)
    assert align.geodesic_error_deg(q_x, x_est) < 1.0


def test_dropout_pairs_are_dropped():
    t = np.array([0, 1, 2, 3_000, 3_001], dtype=np.int64)
    q = np.tile([1.0, 0.0, 0.0, 0.0], (5, 1))
    q_x, _ = align.estimate_extrinsic(q, q, t_ns=t, max_pair_gap_ns=10)
    assert align.geodesic_error_deg(q_x, np.array([1.0, 0, 0, 0])) < 1e-6

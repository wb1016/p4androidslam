import numpy as np

from p4slam_analysis import align, resample


def test_slerp_midpoint_constant_rate():
    rate = np.radians(40.0)
    q0 = np.array([1.0, 0.0, 0.0, 0.0])
    q1 = np.array([np.cos(rate / 2), 0.0, 0.0, np.sin(rate / 2)])
    mid = resample.slerp_pairs(q0, q1, 0.5)
    truth = np.array([np.cos(rate / 4), 0.0, 0.0, np.sin(rate / 4)])
    assert align.geodesic_error_deg(mid, truth) < 1e-6


def test_resample_quaternions_matches_trajectory():
    t = np.arange(0, 2_000_000_000, 1_000_000, dtype=np.int64)
    angles = np.radians(0.01 * t / 1e6)
    q = np.column_stack(
        [np.cos(angles / 2), np.zeros(t.size), np.zeros(t.size), np.sin(angles / 2)]
    )
    grid = np.arange(500_000, 1_500_000_000, 3_300_000, dtype=np.int64)
    out = resample.resample_quaternions(t, q, grid)
    expected_angles = np.radians(0.01 * grid / 1e6)
    want = np.column_stack(
        [
            np.cos(expected_angles / 2),
            np.zeros(grid.size),
            np.zeros(grid.size),
            np.sin(expected_angles / 2),
        ]
    )
    for got, truth in zip(out, want):
        assert align.geodesic_error_deg(got, truth) < 1e-5


def test_resample_vector_linear_and_outside_nan():
    t = np.array([0, 1_000_000_000], dtype=np.int64)
    values = np.array([[0.0, 10.0], [10.0, 20.0]])
    out = resample.resample_vector(
        t, values, np.array([500_000_000, -1], dtype=np.int64)
    )
    assert np.allclose(out[0], [5.0, 15.0])
    assert np.isnan(out[1]).all()


def test_resample_quaternions_max_gap():
    short = np.array([0, 200_000_000, 400_000_000], dtype=np.int64)
    q = np.tile([1.0, 0.0, 0.0, 0.0], (3, 1))
    grid = np.array([100_000_000, 300_000_000, 400_000_000], dtype=np.int64)
    out = resample.resample_quaternions(short, q, grid, max_gap_s=0.5)
    assert np.isfinite(out).all()

    gappy = np.array([0, 1_000_000_000, 2_000_000_000], dtype=np.int64)
    q = np.tile([1.0, 0.0, 0.0, 0.0], (3, 1))
    grid = np.array([500_000_000, 1_500_000_000], dtype=np.int64)
    out = resample.resample_quaternions(gappy, q, grid, max_gap_s=0.6)
    assert np.isnan(out).all()


def test_large_grid_chunking():
    t = np.arange(0, 1_000_000_000, 1_000_000, dtype=np.int64)
    q = np.tile([1.0, 0.0, 0.0, 0.0], (t.size, 1))
    grid = np.arange(0, 999_000_001, 100_000, dtype=np.int64)
    out = resample.resample_quaternions(t, q, grid)
    assert out.shape == (grid.size, 4)
    assert np.isfinite(out).all()

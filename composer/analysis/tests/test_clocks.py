import numpy as np
import pytest

from p4slam_analysis import clocks
from p4slam_analysis.synthetic import gyro_signal

START = 1_700_000_000_000_000_000


def two_streams(duration_s=30.0, offset_ns=75_000_000, drift=20e-6):
    phone_t = START + np.arange(0, int(duration_s * 1e9), 5_000_000, dtype=np.int64)
    nominal = START + np.arange(0, int(duration_s * 1e9), 1_250_000, dtype=np.int64)
    true_t = (nominal + offset_ns + drift * (nominal - START)).astype(np.int64)
    return phone_t, gyro_signal(phone_t), nominal, gyro_signal(true_t)


def test_clock_model_roundtrip():
    model = clocks.ClockModel(offset_ns=123_456_789.0, drift=25e-6, t0_ns=float(START))
    t = START + np.arange(0, 10_000, 625_000, dtype=np.int64)
    back = model.to_stream(model.to_common(t))
    assert np.max(np.abs(back - t)) < 1024.0


def test_recovers_offset_and_drift():
    phone_t, phone_g, p4_t, p4_g = two_streams()
    fit = clocks.fit_clock(phone_t, phone_g, p4_t, p4_g, window_s=5.0, max_lag_s=0.3)
    assert fit.window_centers_ns.size >= 5
    assert abs(fit.model.offset_ns - 75_300_000.0) < 3e6
    assert abs(fit.model.drift - 20e-6) < 5e-6
    assert fit.peak_correlations.min() > 0.5
    mapped = fit.model.to_common(p4_t)
    truth = p4_t + 75_000_000.0 + 20e-6 * (p4_t - START)
    assert np.max(np.abs(mapped - truth)) < 3e6


def test_gyro_norm_fit_survives_arbitrary_rotation():
    phone_t, phone_g, p4_t, p4_g = two_streams()
    angle = 0.9
    rotation = np.array(
        [
            [np.cos(angle), -np.sin(angle), 0.0],
            [np.sin(angle), np.cos(angle), 0.0],
            [0.0, 0.0, -1.0],
        ]
    )
    fit = clocks.fit_clock_gyro(
        phone_t, phone_g, p4_t, p4_g @ rotation.T, window_s=5.0, max_lag_s=0.3
    )
    assert abs(fit.model.offset_ns - 75_300_000.0) < 3e6
    assert abs(fit.model.drift - 20e-6) < 5e-6


def test_zero_drift_recovered():
    phone_t, phone_g, p4_t, p4_g = two_streams(offset_ns=-12_000_000, drift=0.0)
    fit = clocks.fit_clock(phone_t, phone_g, p4_t, p4_g, window_s=5.0, max_lag_s=0.3)
    assert abs(fit.model.offset_ns + 12_000_000) < 3e6
    assert abs(fit.model.drift) < 5e-6


def test_fit_refuses_streams_without_numeric_overlap():
    phone_t = START + np.arange(0, 1_000_000_000, 5_000_000, dtype=np.int64)
    p4_t = (
        START + 16_500_000_000 + np.arange(0, 1_000_000_000, 5_000_000, dtype=np.int64)
    )
    with pytest.raises(ValueError, match="no numeric overlap"):
        clocks.fit_clock(phone_t, np.ones(phone_t.size), p4_t, np.ones(p4_t.size))


def test_repair_ntp_steps():
    mono = START + np.arange(0, 1_000_000_000, 10_000_000, dtype=np.int64)
    ntp = mono + 5_000_000_000
    fixed, info = clocks.repair_ntp_steps(ntp, mono)
    assert info["detected"] is False
    assert np.array_equal(fixed, ntp)

    stepped = ntp.copy()
    stepped[50:] -= 75_000_000
    fixed, info = clocks.repair_ntp_steps(stepped, mono)
    assert info["detected"] is True
    assert info["backward_jumps"] == 1
    assert abs(info["step_ns"] + 75_000_000) < 1000
    assert np.all(np.diff(fixed) > 0)
    assert fixed[-1] == stepped[-1]


def test_write_vio_imu_maps_p4_onto_camera_timeline(tmp_path):
    t = START + np.arange(0, 5_000_000_000, 625_000, dtype=np.int64)
    p4 = {
        "ts_ns": t,
        "gyro": np.full((t.size, 3), 1.5),
        "accel": np.tile([0.0, 0.0, 1.0], (t.size, 1)),
    }
    model = clocks.ClockModel(offset_ns=-1_000_000, drift=10e-6, t0_ns=float(START))
    path = clocks.write_vio_imu(tmp_path / "vio_imu.csv", p4, model, stamp_ns=t)
    from p4slam_analysis import session

    data = session.load_vio_imu(path)
    expected = np.rint(model.to_stream(t.astype(np.float64))).astype(np.int64)
    assert np.array_equal(data["ts_ntp_ns"], expected)
    assert np.array_equal(data["ts_mono_ns"], t)
    assert np.allclose(data["gyro"], 1.5)
    assert np.allclose(data["accel"], [0.0, 0.0, 1.0])
    assert path.read_text().startswith("ts_ntp_ns,ts_mono_ns,ts_gps_ns")

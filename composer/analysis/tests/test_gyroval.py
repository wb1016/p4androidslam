import numpy as np

from p4slam_analysis import gyroval
from p4slam_analysis.synthetic import gyro_signal


def test_strapdown_matches_itself():
    t = np.arange(0, 10_000_000_000, 5_000_000, dtype=np.int64)
    gyro = gyro_signal(t)
    quats, gaps = gyroval.strapdown_gyro(t, gyro)
    assert gaps == 0
    assert np.allclose(quats[0], [1, 0, 0, 0])
    assert np.allclose(np.linalg.norm(quats, axis=1), 1.0)
    result = gyroval.evaluate(t, quats, t, gyro)
    assert abs(result["path_length_deg"]["ratio_gt_over_gyro"] - 1.0) < 1e-6
    assert result["cumulative_disagreement_deg"]["final"] < 1e-4
    assert result["rate_match_median_abs_deg_per_s"] < 1e-3


def test_detects_gyro_scale_error():
    t = np.arange(0, 10_000_000_000, 5_000_000, dtype=np.int64)
    gyro = np.tile([0.0, 0.0, 45.0], (t.size, 1))
    true_quats, _ = gyroval.strapdown_gyro(t, gyro)
    report = gyroval.evaluate(t, true_quats, t, gyro * 1.03)
    assert abs(report["path_length_deg"]["ratio_gt_over_gyro"] - 1 / 1.03) < 1e-3
    assert report["cumulative_disagreement_deg"]["final"] > 5.0


def test_path_length_not_net_angle():
    t = np.arange(0, 10_000_000_000, 5_000_000, dtype=np.int64)
    gyro = np.zeros((t.size, 3))
    gyro[:, 2] = 45.0
    quats = np.tile([1.0, 0.0, 0.0, 0.0], (t.size, 1))
    report = gyroval.evaluate(t, quats, t, gyro)
    assert report["path_length_deg"]["gt"] < 1.0
    assert abs(report["path_length_deg"]["ratio_gt_over_gyro"]) < 1e-6


def test_load_session_imu_phone(tmp_path):
    root = tmp_path / "s"
    (root / "phone").mkdir(parents=True)
    rows = ["ts_ntp_ns,ts_mono_ns,ts_gps_ns,gx_dps,gy_dps,gz_dps,ax_g,ay_g,az_g"]
    for index in range(50):
        stamp = 1_700_000_000_000_000_000 + index * 5_000_000
        rows.append(f"{stamp},{index},0,1,2,3,,,")
    (root / "phone" / "imu_raw.csv").write_text("\n".join(rows) + "\n")
    ts, gyro = gyroval.load_session_imu(root, "phone")
    assert ts.size == 50
    assert np.allclose(gyro[0], [1.0, 2.0, 3.0])

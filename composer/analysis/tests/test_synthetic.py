import json

import numpy as np

from p4slam_analysis import session, synthetic


def test_generated_session_is_valid_and_recoverable(tmp_path):
    root = synthetic.generate_session(tmp_path, duration_s=8.0)
    paths = session.SessionPaths(root)
    assert session.validate(paths) == []
    phone = session.load_phone_imu(paths.phone_imu_csv)
    assert phone["gyro_mask"].sum() == phone["ts_ntp_ns"].size // 2
    assert phone["accel_mask"].sum() == phone["ts_ntp_ns"].size // 2
    p4 = session.load_p4_imu(paths.p4_imu())
    assert p4["ts_ns"].size == 8 * 1600
    assert p4["time_quality"]["input_monotonic"] is True
    fused_ts, fused_q = session.load_fused(paths.p4_fused_bin)
    assert fused_ts.size == 8 * 160
    assert np.allclose(fused_q, [1, 0, 0, 0])
    phone_meta = json.loads(paths.phone_meta.read_text())
    assert phone_meta["video_start_utc_ns"] >= phone_meta["start_boundary_utc_ns"]
    p4_meta = json.loads(paths.p4_meta.read_text())
    assert p4_meta["imu"] == "ICM-45686"
    assert p4_meta["raw_records"] == p4["ts_ns"].size


def test_generated_session_matches_its_metadata_time_base(tmp_path):
    boot = 16_500_000_000 - synthetic.DEFAULT_START_NS
    root = synthetic.generate_session(tmp_path, duration_s=4.0, p4_boot_ns=boot)
    p4_meta = json.loads((root / "p4" / "meta.json").read_text())
    assert p4_meta["time_base"] == "monotonic"
    p4 = session.load_p4_imu(root / "p4" / "imu_raw.bin")
    assert int(p4["ts_ns"][0]) < 1e15

import json
import struct

import numpy as np
import pytest

from p4slam_analysis import session


def raw_records(timestamps, *, seq=None):
    timestamps = np.asarray(timestamps, dtype=np.int64)
    records = np.zeros(timestamps.size, dtype=session.RAW_RECORD_DTYPE)
    records["seq"] = np.arange(timestamps.size) if seq is None else seq
    records["ts_ns"] = timestamps
    records["gyro_dps"] = (0.1, 0.2, 0.3)
    records["accel_g"] = (0.0, 0.0, 1.0)
    records["temp_c"] = 25.0
    return records


def fused_records(timestamps, *, seq=None):
    timestamps = np.asarray(timestamps, dtype=np.int64)
    records = np.zeros(timestamps.size, dtype=session.FUSED_RECORD_DTYPE)
    records["seq"] = np.arange(timestamps.size) if seq is None else seq
    records["ts_ns"] = timestamps
    records["quat"] = (1.0, 0.0, 0.0, 0.0)
    return records


def make_session(tmp_path, *, n=3):
    root = tmp_path / ("20260101_" + "run" + "001" + "_ICM-45686")
    (root / "phone").mkdir(parents=True)
    (root / "p4").mkdir(parents=True)
    (root / "composer").mkdir(parents=True)
    ts = np.arange(n, dtype=np.int64) * 625_000
    session.write_bin(
        root / "p4" / "imu_raw.bin",
        raw_records(ts),
        magic=session.RAW_MAGIC,
        odr_hz=1600,
        imu_name="ICM-45686",
    )
    session.write_bin(
        root / "p4" / "vqf_fused.bin",
        fused_records(ts),
        magic=session.FUSED_MAGIC,
        odr_hz=160,
    )
    (root / "phone" / "imu_raw.csv").write_text(
        "ts_ntp_ns,ts_mono_ns,ts_gps_ns,gx_dps,gy_dps,gz_dps,ax_g,ay_g,az_g\n"
        "1700000000000000000,0,0,1,2,3,,,\n"
        "1700000000005000000,5000000,0,,,,0,0,1\n"
    )
    (root / "phone" / "meta.json").write_text(
        json.dumps({"format": "phone-session-v0"})
    )
    (root / "p4" / "meta.json").write_text(json.dumps({"format": "imu_raw.bin-v1"}))
    return session.SessionPaths(root)


def test_layout_sizes():
    assert session.HEADER_DTYPE.itemsize == 92
    assert session.RAW_RECORD_DTYPE.itemsize == 44
    assert session.FUSED_RECORD_DTYPE.itemsize == 32
    assert session.FOOTER_DTYPE.itemsize == 16


def test_binary_roundtrip(tmp_path):
    paths = make_session(tmp_path)
    header = session.read_bin_header(paths.p4_imu_bin)
    assert header["magic"] == session.RAW_MAGIC
    assert int(header["odr_hz"]) == 1600
    assert header["imu_name"].rstrip(b"\x00") == b"ICM-45686"
    data = session.load_p4_raw(paths.p4_imu_bin)
    assert data["ts_ns"].tolist() == [0, 625_000, 1_250_000]
    assert np.allclose(data["gyro"], [[0.1, 0.2, 0.3]] * 3)
    assert np.allclose(data["accel"], [[0.0, 0.0, 1.0]] * 3)
    assert data["time_quality"]["input_monotonic"] is True


def test_repair_honors_footer_count(tmp_path):
    paths = make_session(tmp_path)
    header = paths.p4_fused_bin.read_bytes()[: session.HEADER_BYTES]
    records = fused_records(np.arange(5) * 625_000).tobytes()
    footer = struct.pack("<8sQ", b"P4END001", 3)
    paths.p4_fused_bin.write_bytes(header + records + footer)

    info = session.repair_bin(paths.p4_fused_bin)
    assert info["records"] == 3
    assert info["dropped_bytes"] == 2 * session.FUSED_RECORD_BYTES
    again = session.repair_bin(paths.p4_fused_bin)
    assert again["records"] == 3 and again["dropped_bytes"] == 0
    ts, _ = session.load_fused(paths.p4_fused_bin)
    assert ts.tolist() == [0, 625_000, 1_250_000]


def test_repair_crash_tail_and_sequence_break(tmp_path):
    paths = make_session(tmp_path)
    records = fused_records(np.arange(5) * 625_000)
    session.write_bin(
        paths.p4_fused_bin,
        records,
        magic=session.FUSED_MAGIC,
        finalized=False,
        stray_tail=b"\x00" * 12,
    )
    assert session.repair_bin(paths.p4_fused_bin)["dropped_bytes"] == 12
    assert paths.p4_fused_bin.stat().st_size == (
        session.HEADER_BYTES + 5 * session.FUSED_RECORD_BYTES
    )

    records = fused_records(np.arange(5) * 625_000, seq=[0, 1, 2, 2, 4])
    session.write_bin(
        paths.p4_fused_bin, records, magic=session.FUSED_MAGIC, finalized=False
    )
    info = session.repair_bin(paths.p4_fused_bin)
    assert info["records"] == 3
    assert info["dropped_bytes"] == 2 * session.FUSED_RECORD_BYTES
    ts, quats = session.load_fused(paths.p4_fused_bin)
    assert ts.tolist() == [0, 625_000, 1_250_000]
    assert quats.shape == (3, 4)


def test_repair_without_footer_keeps_all_complete_records(tmp_path):
    paths = make_session(tmp_path)
    session.write_bin(
        paths.p4_imu_bin,
        raw_records(np.arange(4) * 625_000),
        magic=session.RAW_MAGIC,
        finalized=False,
    )
    info = session.repair_bin(paths.p4_imu_bin)
    assert info["records"] == 4
    assert info["finalized"] is False
    assert info["dropped_bytes"] == 0


def test_load_fused_drops_partial_record(tmp_path):
    paths = make_session(tmp_path)
    session.write_bin(
        paths.p4_fused_bin,
        fused_records([1000, 2000, 3000]),
        magic=session.FUSED_MAGIC,
        finalized=False,
        stray_tail=b"\xff" * 7,
    )
    ts, quats = session.load_fused(paths.p4_fused_bin)
    assert ts.tolist() == [1000, 2000, 3000]
    assert np.allclose(quats, [1, 0, 0, 0])


def test_csv_int64_and_phone_masks(tmp_path):
    paths = make_session(tmp_path)
    phone = session.load_phone_imu(paths.phone_imu_csv)
    assert phone["ts_ntp_ns"].dtype == np.int64
    assert phone["ts_ntp_ns"].tolist() == [
        1_700_000_000_000_000_000,
        1_700_000_000_005_000_000,
    ]
    assert phone["gyro_mask"].tolist() == [True, False]
    assert phone["accel_mask"].tolist() == [False, True]

    single = tmp_path / "single.csv"
    single.write_text(
        "ts_ntp_ns,ts_mono_ns,ts_gps_ns,gx_dps,gy_dps,gz_dps,ax_g,ay_g,az_g\n"
        "1700000000000000001,7,0,1.5,2.5,3.5,,,\n"
    )
    data = session.load_phone_imu(single)
    assert data["ts_ntp_ns"].tolist() == [1_700_000_000_000_000_001]
    assert data["gyro"].shape == (1, 3)
    assert data["gyro"][0].tolist() == [1.5, 2.5, 3.5]


def test_validate_flags_missing_and_bad_binary(tmp_path):
    paths = make_session(tmp_path)
    assert session.validate(paths) == []
    (paths.p4_meta).unlink()
    assert any("meta.json" in problem for problem in session.validate(paths))

    (paths.p4_meta).write_text("{}")
    paths.p4_fused_bin.write_bytes(b"not a header")
    assert any("vqf_fused.bin" in problem for problem in session.validate(paths))


def test_deoverlap_reports_a_backward_reanchor():
    period = 625_000
    first = np.arange(100, dtype=np.int64) * period
    second = 61 * period + np.arange(80, dtype=np.int64) * period
    ts = np.concatenate([first, second])
    keep, quality = session.deoverlap_indices(ts)
    assert quality["backward_jumps"] == 1
    assert quality["input_monotonic"] is False
    assert abs(quality["backward_jump_total_s"] - 38 * period / 1e9) < 1e-12
    assert quality["dropped_records"] == 39
    assert int(keep.sum()) == ts.size - 39
    kept = ts[keep]
    assert np.all(np.diff(kept) == period)
    assert abs(quality["stamp_rate_hz"] - 1600.0) < 1e-6
    assert quality["naive_rate_hz"] > 1.25 * quality["stamp_rate_hz"]
    assert abs(quality["effective_rate_hz"] - 1600.0) < 1e-6


def test_deoverlap_noop_for_clean_log():
    ts = np.arange(200, dtype=np.int64) * 625_000
    keep, quality = session.deoverlap_indices(ts)
    assert keep.all()
    assert quality["input_monotonic"] is True
    assert quality["backward_jumps"] == 0
    assert quality["dropped_records"] == 0


def test_load_meta_names_a_corrupt_file(tmp_path):
    good = tmp_path / "good.json"
    good.write_text('{"fw_version": "0.4.2"}')
    assert session.load_meta(good)["fw_version"] == "0.4.2"
    bad = tmp_path / "bad.json"
    bad.write_bytes(bytes.fromhex("ca 09 58 e9") + b"trailing")
    with pytest.raises(ValueError, match="bad.json"):
        session.load_meta(bad)


def test_p4_imu_prefers_binary_then_csv(tmp_path):
    paths = make_session(tmp_path)
    assert paths.p4_imu() == paths.p4_imu_bin
    csv = paths.p4_imu_csv
    csv.write_text(
        "ts_ns,gx_dps,gy_dps,gz_dps,ax_g,ay_g,az_g,temp_c\n10,1,2,3,0,0,1,25\n"
    )
    paths.p4_imu_bin.unlink()
    data = session.load_p4_imu(paths.p4_imu())
    assert data["ts_ns"].tolist() == [10]
    assert np.allclose(data["gyro"], [[1, 2, 3]])

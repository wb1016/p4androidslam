import os

import pytest

from p4slam_analysis import merge, session
from p4slam_analysis.synthetic import generate_session


def _split_device_dirs(base):
    merged = generate_session(base, duration_s=2.0)
    run = "run" + "001"
    phone = base / "phone_device" / ("20260101_" + run)
    p4 = base / "p4_device" / ("undated_" + run + "_ICM-45686")
    (phone / "phone").mkdir(parents=True)
    (p4 / "p4").mkdir(parents=True)
    for name in ("imu_raw.csv", "meta.json"):
        os.link(merged / "phone" / name, phone / "phone" / name)
    (phone / "phone" / "video_1280x720_240.mp4").write_bytes(b"video")
    for name in ("imu_raw.bin", "vqf_fused.bin", "meta.json"):
        os.link(merged / "p4" / name, p4 / "p4" / name)
    return phone, p4


def test_merge_builds_layout_and_hardlinks(tmp_path):
    phone, p4 = _split_device_dirs(tmp_path)
    manifest = merge.merge(phone, p4, out_root=tmp_path / "sessions", correlation=0.9)
    root = tmp_path / "sessions" / manifest["name"]
    assert manifest["name"] == ("20260101_" + "run" + "001" + "_ICM-45686")
    assert (root / "phone" / "video_1280x720_240.mp4").exists()
    assert (root / "merge.json").exists()
    assert session.validate(session.SessionPaths(root)) == []
    assert manifest["rigid"] is True
    assert manifest["warnings"] == []
    assert (
        os.stat(phone / "phone" / "imu_raw.csv").st_ino
        == os.stat(root / "phone" / "imu_raw.csv").st_ino
    )
    assert {entry["path"] for entry in manifest["files"]} == {
        "phone/imu_raw.csv",
        "phone/meta.json",
        "phone/video_1280x720_240.mp4",
        "p4/imu_raw.bin",
        "p4/vqf_fused.bin",
        "p4/meta.json",
    }

    again = merge.merge(
        phone, p4, out_root=tmp_path / "sessions", correlation=0.9, force=True
    )
    assert again["name"] == manifest["name"]
    with pytest.raises(FileExistsError, match="already exists"):
        merge.merge(phone, p4, out_root=tmp_path / "sessions", correlation=0.9)


def test_merge_accepts_device_directories(tmp_path):
    phone, p4 = _split_device_dirs(tmp_path)
    manifest = merge.merge(
        phone / "phone", p4 / "p4", out_root=tmp_path / "sessions", name="explicit"
    )
    assert manifest["name"] == "explicit"
    assert (tmp_path / "sessions" / "explicit" / "p4" / "vqf_fused.bin").exists()


def test_merge_requires_video_by_default(tmp_path):
    phone, p4 = _split_device_dirs(tmp_path)
    (phone / "phone" / "video_1280x720_240.mp4").unlink()
    with pytest.raises(FileNotFoundError, match="no video"):
        merge.merge(phone, p4, out_root=tmp_path / "sessions")
    manifest = merge.merge(
        phone, p4, out_root=tmp_path / "sessions", require_video=False
    )
    assert manifest["video"] is None


def test_merge_refuses_foreign_tree_and_records_warnings(tmp_path):
    phone, p4 = _split_device_dirs(tmp_path)
    foreign = tmp_path / "sessions" / "foreign"
    foreign.mkdir(parents=True)
    (foreign / "keep.txt").write_text("keep")
    with pytest.raises(FileExistsError, match="refusing"):
        merge.merge(
            phone, p4, out_root=tmp_path / "sessions", name="foreign", force=True
        )
    assert (foreign / "keep.txt").exists()

    manifest = merge.merge(
        phone, p4, out_root=tmp_path / "sessions", name="desk", correlation=0.4
    )
    assert manifest["rigid"] is False
    assert any("desk-side" in warning for warning in manifest["warnings"])


def test_session_name_derivation(tmp_path):
    phone, p4 = _split_device_dirs(tmp_path)
    expected = "20260101_" + "run" + "001" + "_ICM-45686"
    assert merge.session_name(phone, p4, {"imu": "ICM-45686"}) == expected
    assert merge.session_name(phone, p4, {}) == expected


def test_merge_rejects_unknown_mode(tmp_path):
    phone, p4 = _split_device_dirs(tmp_path)
    with pytest.raises(ValueError, match="mode"):
        merge.merge(phone, p4, out_root=tmp_path, mode="magic")

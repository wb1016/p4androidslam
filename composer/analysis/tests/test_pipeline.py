import json
import sys
from pathlib import Path

import numpy as np
import pytest

from p4slam_analysis import acceptance, pipeline, session, synthetic

SETTINGS = Path(__file__).resolve().parents[2] / "config" / "rvio2-p4slam.example.yaml"

STUB = """#!{python}
import argparse, json, os
from pathlib import Path
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument('--vio'); ap.add_argument('--settings'); ap.add_argument('--session')
ap.add_argument('--out'); ap.add_argument('--imu'); ap.add_argument('--video-t0-ns', type=int)
args = ap.parse_args()
mode = os.environ.get('P4SLAM_STUB_MODE', 'healthy')
t = np.loadtxt(args.imu, delimiter=',', skiprows=1, usecols=0).astype(np.int64)[::10]
out = Path(args.out); out.parent.mkdir(parents=True, exist_ok=True)
with out.open('w') as f:
    f.write('ts_ns,qw,qx,qy,qz,px,py,pz\\n')
    for i, stamp in enumerate(t):
        if mode == 'jump' and i >= 50:
            q = '0,0,0,1'; p = '0,0,0'
        elif mode == 'position' and i >= 50:
            q = '1,0,0,0'; p = '0.5,0,0'
        else:
            q = '1,0,0,0'; p = '0,0,0'
        f.write(f'{{int(stamp)}},{{q}},{{p}}\\n')
directory = out.parent
(directory / 'vio_init.json').write_text(json.dumps({{
    'attempted': True, 'static_ok': True, 'disabled': False,
    'window_s': 1.0, 'window_rot_deg': 0.2, 'mean_rate_dps': 0.3,
    'accel_norm_ms2': 9.81, 'elapsed_s': 1.0}}))
(directory / 't_bc0_online.json').write_text(json.dumps({{
    't_ci_norm_m': 0.04, 'td_s': 0.0, 'q_ci_from_seed_deg': 0.5,
    'warnings': []}}))
print('[rvio-frontend] 100 frames, 100 poses')
"""


def _stub(tmp_path):
    path = tmp_path / "vio_stub.py"
    path.write_text(STUB.format(python=sys.executable))
    path.chmod(0o755)
    return path


def test_stop_after_clock_needs_no_vio(tmp_path):
    root = synthetic.generate_session(tmp_path, duration_s=8.0)
    artifacts = pipeline.run(root, stop_after="clock")
    assert artifacts["stopped_after"] == "clock"
    assert "benchmark" not in artifacts and "shards" not in artifacts
    assert "gt" not in artifacts
    assert abs(artifacts["clock"]["offset_ns"] + 75e6) < 3e6
    assert abs(artifacts["clock"]["drift_ppm"] + 20.0) < 5.0
    assert Path(artifacts["vio_imu"]).exists()
    report = json.loads(Path(artifacts["qa"]).read_text())
    assert report["flags"] == ["ok"], report["flags"]
    assert report["clock"]["windows"] > 0
    assert report["p4_time_quality"]["input_monotonic"] is True


def test_stop_after_validation(tmp_path):
    with pytest.raises(ValueError, match="stop_after"):
        pipeline.run(tmp_path, stop_after="bogus")


def test_boot_relative_clock_is_seeded(tmp_path):
    boot = 16_500_000_000 - synthetic.DEFAULT_START_NS
    root = synthetic.generate_session(tmp_path, duration_s=8.0, p4_boot_ns=boot)
    artifacts = pipeline.run(root, stop_after="clock")
    assert artifacts["clock"]["seed_source"] == "start_boundary"
    phone_meta = json.loads((root / "phone" / "meta.json").read_text())
    p4_meta = json.loads((root / "p4" / "meta.json").read_text())
    expected_seed = phone_meta["start_boundary_utc_ns"] - p4_meta["start_boundary_ns"]
    assert artifacts["clock"]["seed_ns"] == expected_seed
    assert abs(artifacts["clock"]["offset_ns"] + expected_seed) < 3e6
    vio = session.load_vio_imu(Path(artifacts["vio_imu"]))
    phone_t = session.load_phone_imu(root / "phone" / "imu_raw.csv")["ts_ntp_ns"]
    assert abs(int(vio["ts_ntp_ns"][0]) - int(phone_t[0])) < 1_000_000_000
    assert int(vio["ts_mono_ns"][0]) < 1e15
    report = json.loads(Path(artifacts["qa"]).read_text())
    assert report["flags"] == ["ok"], report["flags"]
    assert abs(report["clock_vs_acoustic_offset_ns"]) < 20e6


def test_end_to_end_with_a_vio_stub(tmp_path):
    root = synthetic.generate_session(tmp_path, duration_s=8.0)
    stub = _stub(tmp_path)
    artifacts = pipeline.run(root, vio_binary=stub, settings=SETTINGS)
    assert artifacts["gt_imu_source"] == "p4"
    gate = json.loads(Path(artifacts["acceptance"]).read_text())
    assert gate["ok"] is True, gate
    assert gate["gt_mode"] == "rvio2"
    assert gate["reused_gt"] is False
    benchmark = json.loads(Path(artifacts["benchmark"]).read_text())
    assert benchmark["n_samples"] > 10_000
    assert "geodesic_abs_deg" in benchmark
    assert "yaw_drift_deg_per_min" in benchmark
    shards = sorted((root / "composer").glob("dataset-*.npz"))
    assert shards
    data = np.load(shards[0])
    assert "valid" in data.files
    assert data["valid"].shape[0] == data["ts_ns"].shape[0]
    assert data["gt_quat"].shape == (data["ts_ns"].size, 4)
    report = json.loads(Path(artifacts["qa"]).read_text())
    assert report["flags"] == ["ok"], report["flags"]
    floor = report["gt_error_floor"]
    assert floor["accel_source"] == "p4_imu"
    assert floor["median_deg"] < acceptance.GT_FLOOR_MEDIAN_MAX_DEG
    assert artifacts["gt_gravity_offset"]["median_deg"] < 1.0
    refine = json.loads(Path(artifacts["t_bc0_refine"]).read_text())
    assert np.isfinite(refine["deviation_from_identity_deg"])


def test_pipeline_refuses_vio_without_settings(tmp_path):
    root = synthetic.generate_session(tmp_path, duration_s=4.0)
    with pytest.raises(ValueError, match="settings"):
        pipeline.run(root, vio_binary=_stub(tmp_path))


def test_pipeline_rejects_a_discontinuous_gt(tmp_path, monkeypatch):
    root = synthetic.generate_session(tmp_path, duration_s=8.0)
    monkeypatch.setenv("P4SLAM_STUB_MODE", "jump")
    with pytest.raises(acceptance.SessionRejected, match="attitude jumps"):
        pipeline.run(root, vio_binary=_stub(tmp_path), settings=SETTINGS)
    paths = session.SessionPaths(root)
    rejected = paths.gt_csv.with_name("gt_orientation.rejected.csv")
    assert rejected.exists()
    assert not paths.gt_csv.exists()


def test_position_jump_is_flagged_not_rejected(tmp_path, monkeypatch):
    root = synthetic.generate_session(tmp_path, duration_s=8.0)
    monkeypatch.setenv("P4SLAM_STUB_MODE", "position")
    artifacts = pipeline.run(root, vio_binary=_stub(tmp_path), settings=SETTINGS)
    gate = json.loads(Path(artifacts["acceptance"]).read_text())
    assert gate["ok"] is True
    assert gate["position_policy"] == "flag"
    assert gate["position_reasons"]
    report = json.loads(Path(artifacts["qa"]).read_text())
    assert any("position diverged" in flag for flag in report["flags"])


def test_reuse_gt_is_explicit(tmp_path):
    root = synthetic.generate_session(tmp_path, duration_s=6.0)
    stub = _stub(tmp_path)
    pipeline.run(root, vio_binary=stub, settings=SETTINGS)
    paths = session.SessionPaths(root)
    assert paths.gt_csv.exists()
    with pytest.raises(FileNotFoundError, match="reuse_gt=False"):
        pipeline.run(root, vio_binary=None)
    reused = pipeline.run(root, vio_binary=None, reuse_gt=True)
    assert reused["gt_reused"] is True
    assert reused["gt_imu_source"] == "p4"


def test_vio_command_contains_the_contract(tmp_path):
    args_file = tmp_path / "args.txt"
    stub = tmp_path / "stub.sh"
    stub.write_text("#!/bin/sh\nprintf '%s\\n' \"$@\" > " + str(args_file) + "\n")
    stub.chmod(0o755)
    log = tmp_path / "vio.log"
    pipeline.run_vio_binary(
        tmp_path,
        stub,
        settings=Path("settings.yaml"),
        imu_path=tmp_path / "composer" / "vio_imu.csv",
        video_t0_ns=1_794_742_388_534_045_363,
        log_path=log,
    )
    args = args_file.read_text().splitlines()
    assert args[:2] == ["--vio", "rvio2"]
    assert "--settings" in args and "--session" in args
    assert args[args.index("--video-t0-ns") + 1] == "1794742388534045363"
    assert log.exists()

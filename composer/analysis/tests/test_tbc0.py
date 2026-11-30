import json

import numpy as np
import pytest

from p4slam_analysis.cli import compare_calib, tbc0_iterate, tbc0_measure

SETTINGS = """%YAML:1.0
INI.UseGroundTruthCalib: 0
Camera.T_BC0: !!opencv-matrix
   rows: 4
   cols: 4
   dt: f
   data: [ 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 ]
Camera.T_BC0_GT: !!opencv-matrix
   rows: 4
   cols: 4
   dt: f
   data: [ 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 ]
"""


def test_axis_parsing_and_handedness():
    assert np.allclose(tbc0_measure.parse_axis("-Z"), [0, 0, -1])
    assert tbc0_measure.join_negative_values(["--cam-y", "-x", "--out", "f"]) == [
        "--cam-y=-x",
        "--out",
        "f",
    ]
    with pytest.raises(ValueError, match="LEFT-handed"):
        tbc0_measure.rotation_from_axes(
            tbc0_measure.parse_axis("+x"),
            tbc0_measure.parse_axis("+y"),
            tbc0_measure.parse_axis("-z"),
        )


def test_bench_reading_conversion_and_block_rewrite(tmp_path):
    rotation = tbc0_measure.rotation_from_axes(
        tbc0_measure.parse_axis("+x"),
        tbc0_measure.parse_axis("+y"),
        tbc0_measure.parse_axis("+z"),
    )
    translation = tbc0_measure.t_ic_from_imu_in_camera(rotation, [83, 22, 27])
    assert np.allclose(translation, [-83, -22, -27])
    transform = tbc0_measure.build_transform(rotation, translation)
    out = tbc0_measure.write_t_bc0_blocks(SETTINGS, transform)
    assert out.count("Camera.T_BC0_GT") == 1
    _block, parsed = tbc0_iterate.read_t_bc0_block(out)
    assert np.allclose(parsed[:3, 3], [-0.083, -0.022, -0.027])
    assert np.allclose(parsed[3], [0, 0, 0, 1])
    pinned = tbc0_measure.set_use_ground_truth_calib(out, 1)
    assert "INI.UseGroundTruthCalib: 1" in pinned


def test_seed_from_online_inverts_system_mapping():
    online = {"q_ci_xyzw": [0.1, -0.2, 0.3, 0.927], "t_ci": [0.02, -0.01, 0.05]}
    online["q_ci_xyzw"] = (
        np.array(online["q_ci_xyzw"]) / np.linalg.norm(online["q_ci_xyzw"])
    ).tolist()
    old = np.eye(4)
    seed = tbc0_iterate.seed_from_online(old, online)
    rotation_ic = seed[:3, :3]
    rotation_ci = tbc0_iterate.rot_to_mat(online["q_ci_xyzw"]).T
    assert np.allclose(rotation_ic, rotation_ci)
    assert np.allclose(-rotation_ic.T @ seed[:3, 3], online["t_ci"])


def _calib(**overrides):
    data = {
        "width": 1280,
        "height": 720,
        "views": 20,
        "fx": 900.0,
        "fy": 900.0,
        "cx": 640.0,
        "cy": 360.0,
        "k1": -0.1,
        "k2": 0.05,
        "k3": 0.0,
        "rms_px": 0.4,
    }
    data.update(overrides)
    return data


def test_compare_calib_pass_and_fail(tmp_path, monkeypatch):
    first = tmp_path / "a.json"
    second = tmp_path / "b.json"
    first.write_text(json.dumps(_calib()))
    second.write_text(json.dumps(_calib(fx=903.0, fy=903.0)))
    monkeypatch.setattr("sys.argv", ["prog", str(first), str(second)])
    assert compare_calib.main() == 0

    second.write_text(json.dumps(_calib(fx=1200.0)))
    monkeypatch.setattr("sys.argv", ["prog", str(first), str(second)])
    assert compare_calib.main() == 1

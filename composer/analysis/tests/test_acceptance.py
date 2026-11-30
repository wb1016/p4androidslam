import numpy as np
import pytest

from p4slam_analysis import acceptance


def _quat_z(deg):
    angle = np.radians(deg) / 2.0
    return np.array([np.cos(angle), 0.0, 0.0, np.sin(angle)])


def _gt(n=500, *, jump_at=None, jump_deg=90.0, pos_jump_at=None):
    ts = np.arange(n, dtype=np.int64) * 4_166_667
    quats = np.tile([1.0, 0.0, 0.0, 0.0], (n, 1))
    if jump_at is not None:
        quats[jump_at:] = _quat_z(jump_deg)
    pos = np.zeros((n, 3))
    if pos_jump_at is not None:
        pos[pos_jump_at:] = [0.5, 0.0, 0.0]
    return ts, quats, pos


def test_vio_init_gate():
    good = acceptance.vio_init_gate(
        {
            "attempted": True,
            "static_ok": True,
            "window_s": 0.504,
            "window_rot_deg": 0.42,
            "mean_rate_dps": 0.81,
            "accel_norm_ms2": 9.81,
            "elapsed_s": 1.2,
        }
    )
    assert good["ok"] is True and good["status"] == "evaluated"
    bad = acceptance.vio_init_gate(
        {
            "attempted": True,
            "static_ok": False,
            "window_s": 0.504,
            "window_rot_deg": 9.3,
            "mean_rate_dps": 18.55,
            "accel_norm_ms2": 9.81,
            "elapsed_s": 0.51,
        }
    )
    assert bad["ok"] is False
    assert any("NON-static window" in reason for reason in bad["reasons"])
    assert acceptance.vio_init_gate(None)["status"] == "skipped"
    assert acceptance.vio_init_gate({"attempted": False})["status"] == "skipped"
    disabled = acceptance.vio_init_gate(
        {"attempted": True, "static_ok": False, "disabled": True}
    )
    assert disabled["ok"] is True and disabled["status"] == "disabled"


def test_extrinsic_gate():
    good = acceptance.extrinsic_gate(
        {
            "t_ci_norm_m": 0.042,
            "td_s": -0.0011,
            "q_ci_from_seed_deg": 3.2,
            "warnings": [],
        }
    )
    assert good["ok"] is True and good["status"] == "evaluated"
    assert good["thresholds"]["t_max_m"] == acceptance.EXTRINSIC_T_MAX_M

    bad = acceptance.extrinsic_gate(
        {"t_ci_norm_m": 0.92, "td_s": 0.00636, "q_ci_from_seed_deg": 68.5}
    )
    assert bad["ok"] is False
    assert any("0.920 m exceeds" in reason for reason in bad["reasons"])
    assert any(
        "68.5 deg from the Camera.T_BC0 seed" in reason for reason in bad["reasons"]
    )
    assert len(bad["reasons"]) == 2

    timing = acceptance.extrinsic_gate(
        {"t_ci_norm_m": 0.03, "td_s": -0.064, "q_ci_from_seed_deg": 1.0}
    )
    assert timing["ok"] is False
    assert "64.0 ms exceeds" in timing["reasons"][0]

    assert acceptance.extrinsic_gate(None)["status"] == "skipped"
    legacy = acceptance.extrinsic_gate({"q_ci_xyzw": [0, 0, 0, 1]})
    assert legacy["ok"] is True and legacy["status"] == "skipped"
    warnings = acceptance.extrinsic_gate(
        {"warnings": ["translation norm 0.920 m exceeds"]}
    )
    assert warnings["ok"] is False
    assert any("0.920 m" in reason for reason in warnings["reasons"])


def test_gt_floor_and_gravity_gates():
    floor = acceptance.gt_floor_gate(
        {"static_samples": 1000, "median_deg": 71.0, "p90_deg": 80.0}
    )
    assert floor["ok"] is False
    assert any("GT error floor" in reason for reason in floor["reasons"])
    assert (
        acceptance.gt_floor_gate({"static_samples": 12, "note": "too few"})["status"]
        == "inconclusive"
    )
    assert acceptance.gt_floor_gate(None)["status"] == "skipped"

    gravity = acceptance.gt_gravity_gate(
        {"median_deg": 102.1, "p90_deg": 120.0, "first_10s_deg": 90.0, "samples": 1000}
    )
    assert gravity["ok"] is False
    assert any("gravity disagrees" in reason for reason in gravity["reasons"])
    assert acceptance.gt_gravity_gate({"median_deg": 0.6})["ok"] is True
    assert acceptance.gt_gravity_gate(None)["status"] == "skipped"

    combined = acceptance.combine(
        acceptance.gt_floor_gate({"static_samples": 12}), gravity
    )
    assert combined["ok"] is False


def test_gt_continuity():
    ts, quats, pos = _gt()
    smooth = acceptance.gt_continuity(ts, quats, pos)
    assert smooth["ok"] is True, smooth
    assert smooth["max_step_deg"] == 0.0
    assert smooth["max_gap_s"] < 0.01

    ts, quats, pos = _gt(jump_at=200, jump_deg=118.0)
    jump = acceptance.gt_continuity(ts, quats, pos)
    assert jump["ok"] is False
    assert jump["max_step_deg"] >= 100
    assert any("attitude jumps" in reason for reason in jump["reasons"])

    ts, quats, pos = _gt(pos_jump_at=200)
    flagged = acceptance.gt_continuity(ts, quats, pos)
    assert flagged["ok"] is True
    assert flagged["position_policy"] == "flag"
    assert any("position jumps" in reason for reason in flagged["position_reasons"])
    strict = acceptance.gt_continuity(ts, quats, pos, position_policy="reject")
    assert strict["ok"] is False
    with pytest.raises(ValueError, match="position_policy"):
        acceptance.gt_continuity(ts, quats, pos, position_policy="ignore")


def test_gt_continuity_gap_and_nonfinite():
    ts, quats, pos = _gt(n=100)
    ts = ts.copy()
    ts[50:] += 1_000_000_000
    assert any(
        "timestamp gap" in reason
        for reason in acceptance.gt_continuity(ts, quats, pos)["reasons"]
    )
    quats = quats.copy()
    quats[10] = np.nan
    assert any(
        "non-finite" in reason
        for reason in acceptance.gt_continuity(ts, quats, pos)["reasons"]
    )


def test_vio_log_gate():
    many = "\n".join(["Visual Tracking: lost all features"] * 10_000)
    result = acceptance.vio_log_gate(many, n_frames=50_000)
    assert result["ok"] is False
    assert result["lost_fraction"] > acceptance.LOST_FRACTION_MAX

    one_second = "\n".join(["Visual Tracking: lost all features"] * 300)
    result = acceptance.vio_log_gate(one_second, n_frames=100_000)
    assert result["ok"] is False
    assert result["lost_fraction"] < acceptance.LOST_FRACTION_MAX
    assert any("continuously" in reason for reason in result["reasons"])

    practice = "\n".join(["Visual Tracking: lost all features"] * 300)
    result = acceptance.vio_log_gate(practice, n_frames=28_724)
    assert result["lost_fraction"] > 0.01
    assert acceptance.vio_log_gate(None)["status"] == "skipped"


def test_video_gate():
    corrupt = {
        "ok": False,
        "green_fraction": 0.75,
        "black_fraction": 0.0,
        "first_bad_frame": 0,
        "frames": 400,
        "featureless_fraction": 0.0,
        "featureless_longest_run_s": 0.0,
        "texture_p10": 0.3,
        "feature_ok": True,
    }
    result = acceptance.video_gate(corrupt)
    assert result["ok"] is False
    assert any("encoder artifacts" in reason for reason in result["reasons"])

    poor = {
        "ok": True,
        "green_fraction": 0.0,
        "black_fraction": 0.0,
        "first_bad_frame": None,
        "frames": 1000,
        "featureless_fraction": 0.4,
        "featureless_longest_run_s": 3.0,
        "texture_p10": 0.01,
        "feature_ok": False,
    }
    result = acceptance.video_gate(poor)
    assert result["ok"] is False
    assert len(result["reasons"]) == 2

    healthy = dict(
        poor, featureless_fraction=0.0, featureless_longest_run_s=0.0, feature_ok=True
    )
    assert acceptance.video_gate(healthy)["ok"] is True
    assert acceptance.video_gate(None)["status"] == "skipped"
    legacy = {"ok": True, "feature_ok": None}
    assert acceptance.video_gate(legacy)["status"] == "unavailable"


def test_combine_union_of_reasons():
    combined = acceptance.combine(
        acceptance._result(False, ["a"]),
        acceptance._result(True, [], status="evaluated"),
        acceptance._result(False, [], status="skipped"),
    )
    assert combined["ok"] is False
    assert combined["reasons"] == ["a"]

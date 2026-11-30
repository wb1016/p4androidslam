import json

from p4slam_analysis import synthetic
from p4slam_analysis.cli import pair


def test_pair_scores_a_synthetic_rigid_pair(tmp_path):
    root = synthetic.generate_session(tmp_path, duration_s=12.0)
    result = pair.score(root, root / "p4")
    assert "error" not in result, result
    assert result["corr"] > 0.95
    assert result["tie_ok"] is True
    assert result["rigid"] is True
    assert result["coverage"] > 0.9


def test_pair_reports_a_missing_acoustic_seed(tmp_path):
    root = synthetic.generate_session(tmp_path, duration_s=4.0)
    meta = json.loads((root / "p4" / "meta.json").read_text())
    meta["s_onset_ns"] = 0
    (root / "p4" / "meta.json").write_text(json.dumps(meta))
    result = pair.score(root, root / "p4")
    assert "no acoustic seed" in result["error"]

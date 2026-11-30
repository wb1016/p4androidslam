import sys

import pytest

from p4slam_analysis.cli import (
    compare_calib,
    gt_diag,
    merge_cli,
    pair,
    pipeline_cli,
    static_init_sim,
    synthetic_session,
    tbc0_iterate,
    tbc0_measure,
    video_integrity,
    xval,
)


@pytest.mark.parametrize(
    "module",
    [
        compare_calib,
        gt_diag,
        merge_cli,
        pair,
        pipeline_cli,
        static_init_sim,
        synthetic_session,
        tbc0_iterate,
        tbc0_measure,
        video_integrity,
        xval,
    ],
)
def test_help_exits_cleanly(module, monkeypatch, capsys):
    monkeypatch.setattr(sys, "argv", ["prog", "--help"])
    with pytest.raises(SystemExit) as exc:
        module.main()
    assert exc.value.code == 0
    assert "usage:" in capsys.readouterr().out.lower()


def test_pipeline_settings_resolution(monkeypatch):
    parser = pipeline_cli.build_parser()
    args = parser.parse_args(["session", "--stop-after", "clock"])
    assert pipeline_cli.resolve_settings(args, parser) is None
    args = parser.parse_args(["session"])
    settings = pipeline_cli.resolve_settings(args, parser)
    assert settings is not None
    assert settings.name.endswith(".yaml")

from p4slam_analysis import video


def _scan(n, *, green=(), black=(), frozen=(), texture=0.3):
    return {
        "n": n,
        "green": list(green),
        "black": list(black),
        "frozen": list(frozen),
        "texture": [texture] * n,
    }


def test_summarize_flags_75_percent_green():
    summary = video.summarize(_scan(400, green=range(300)))
    assert summary["frames"] == 400
    assert summary["green"] == 300
    assert summary["green_fraction"] == 0.75
    assert summary["first_bad_frame"] == 0
    assert summary["ok"] is False


def test_summarize_accepts_healthy_video():
    summary = video.summarize(_scan(300))
    assert summary["ok"] is True
    assert summary["green_fraction"] == 0.0
    assert summary["first_bad_frame"] is None
    assert summary["feature_ok"] is True


def test_black_frames_and_frozen_are_separate():
    assert video.summarize(_scan(100, black=range(5)))["ok"] is False
    frozen = video.summarize(_scan(300, frozen=range(20)))
    assert frozen["ok"] is True
    assert frozen["frozen"] == 20


def test_featureless_binning():
    texture = [0.005] * 480 + [0.3] * 520
    summary = video.summarize(_scan(1000, texture=0.3), fps=240.0)
    assert summary["feature_ok"] is True
    summary = video.summarize(
        {"n": 1000, "green": [], "black": [], "frozen": [], "texture": texture}
    )
    assert summary["featureless"] == 480
    assert summary["featureless_fraction"] == 0.48
    assert summary["featureless_longest_run_s"] == 2.0
    assert summary["feature_ok"] is False
    assert summary["ok"] is True


def test_run_info_and_longest_run():
    assert video.run_info([]) == "-"
    assert "count=3" in video.run_info([4, 5, 6])
    assert "longest_run=3" in video.run_info([1, 2, 3, 10, 11])

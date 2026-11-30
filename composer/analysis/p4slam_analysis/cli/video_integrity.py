"""``p4slam-video-integrity``: classify recorded video frames.

Exit status: 0 healthy, 1 corruption or feature poverty, 2 scan error.
"""

from __future__ import annotations

import argparse
from pathlib import Path

from .. import video


def main() -> int:
    parser = argparse.ArgumentParser(
        description="scan session videos for encoder artifacts and texture"
    )
    parser.add_argument("videos", nargs="+", type=Path)
    parser.add_argument(
        "--fps",
        type=float,
        default=240.0,
        help="nominal frame rate for texture binning",
    )
    args = parser.parse_args()

    worst = 0
    for path in args.videos:
        try:
            result = video.scan(path)
        except Exception as exc:
            print(f"{path}\n  ERROR {exc}")
            worst = max(worst, 2)
            continue
        n = result["n"] or 1
        summary = video.summarize(result, fps=args.fps)
        print(path)
        print(f"  frames={result['n']}")
        for key in ("green", "black", "frozen"):
            count = len(result[key])
            print(
                f"  {key:10s} {count:6d} ({100 * count / n:5.1f}%)  "
                f"{video.run_info(result[key])}"
            )
        if "featureless" in summary:
            print(
                f"  featureless {summary['featureless']:5d} "
                f"({summary['featureless_fraction'] * 100:5.1f}%)  "
                f"longest {summary['featureless_longest_run_s']:.1f} s, "
                f"texture p10 {summary['texture_p10']:.3f}"
            )
        if (
            len(result["green"]) / n > video.GREEN_FRACTION_MAX
            or len(result["black"]) / n > video.BLACK_FRACTION_MAX
        ):
            print("  FAIL: encoder artifacts; do not use for VIO or calibration")
            worst = max(worst, 1)
        elif summary.get("feature_ok") is False:
            print("  FAIL: feature-poor scene; VIO will lose tracking")
            worst = max(worst, 1)
        else:
            print("  ok")
    return worst

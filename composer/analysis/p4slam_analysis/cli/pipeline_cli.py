"""``p4slam-pipeline``: run the composer pipeline on one session."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from .. import acceptance, pipeline


def _composer_root() -> Path:
    return Path(__file__).resolve().parents[3]


def default_settings() -> Path | None:
    """Prefer the local calibrated config, then the shipped example."""
    root = _composer_root()
    calibrated = root / "config" / "rvio2-p4slam.yaml"
    if calibrated.exists():
        return calibrated
    example = root / "config" / "rvio2-p4slam.example.yaml"
    if example.exists():
        return example
    return None


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="run the composer pipeline for one session"
    )
    parser.add_argument("session_dir", type=Path)
    parser.add_argument(
        "vio_binary",
        nargs="?",
        type=Path,
        default=None,
        help="composer/build/p4-vio (required unless the run stops before VIO)",
    )
    parser.add_argument(
        "--stop-after",
        choices=pipeline.STAGES,
        default=None,
        help="stop after this stage (for example clock)",
    )
    parser.add_argument(
        "--settings",
        type=Path,
        default=None,
        help="R-VIO2 settings; default: composer/config/rvio2-p4slam.yaml, "
        "then the shipped .example.yaml",
    )
    parser.add_argument(
        "--out",
        type=Path,
        default=None,
        help="output directory (default: <session>/composer)",
    )
    parser.add_argument(
        "--no-video-check",
        action="store_true",
        help="skip the video integrity and texture scan",
    )
    parser.add_argument(
        "--reuse-gt",
        action="store_true",
        help="reuse an existing gt_orientation.csv instead of rerunning VIO",
    )
    parser.add_argument(
        "--no-gates",
        action="store_true",
        help="record acceptance results without rejecting the run",
    )
    parser.add_argument(
        "--allow-poor-video",
        action="store_true",
        help="continue when the pre-VIO video gate fails",
    )
    parser.add_argument(
        "--allow-bad-gt",
        action="store_true",
        help="keep a GT that fails a post-VIO gate",
    )
    parser.add_argument(
        "--vio-log",
        type=Path,
        default=None,
        help="front-end log path (default: <out>/vio_log.txt)",
    )
    parser.add_argument(
        "--position-policy",
        choices=acceptance.POSITION_POLICIES,
        default=acceptance.POSITION_POLICY,
        help="whether a GT position jump rejects an orientation GT",
    )
    return parser


def resolve_settings(
    args: argparse.Namespace, parser: argparse.ArgumentParser
) -> Path | None:
    if args.settings is not None:
        return args.settings
    if args.stop_after is not None:
        if pipeline.STAGES.index(args.stop_after) < pipeline.STAGES.index("vio"):
            return None
    if args.reuse_gt:
        return None
    settings = default_settings()
    if settings is None:
        parser.error(
            "--settings is required: no composer/config/rvio2-p4slam.yaml or "
            "rvio2-p4slam.example.yaml was found"
        )
    if settings.name.endswith(".example.yaml"):
        print(f"warning: using placeholder settings {settings}", file=sys.stderr)
    return settings


def main() -> int:
    parser = build_parser()
    args = parser.parse_args()
    settings = resolve_settings(args, parser)
    artifacts = pipeline.run(
        args.session_dir,
        vio_binary=args.vio_binary,
        settings=settings,
        out_dir=args.out,
        stop_after=args.stop_after,
        check_video=not args.no_video_check,
        reuse_gt=args.reuse_gt,
        enforce_gates=not args.no_gates,
        allow_poor_video=args.allow_poor_video,
        allow_bad_gt=args.allow_bad_gt,
        vio_log=args.vio_log,
        position_policy=args.position_policy,
    )
    print(json.dumps(artifacts, indent=2, default=str))
    return 0

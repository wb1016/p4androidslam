"""``p4slam-merge``: build the merged session layout from two device dirs."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from .. import merge as merge_module


def main() -> int:
    parser = argparse.ArgumentParser(
        description="merge phone and recorder session directories"
    )
    parser.add_argument("phone", type=Path)
    parser.add_argument("p4", type=Path)
    parser.add_argument(
        "--out-root",
        type=Path,
        default=Path("sessions"),
        help="destination root (default: ./sessions)",
    )
    parser.add_argument("--name", default=None)
    parser.add_argument("--mode", choices=merge_module.LINK_MODES, default="hardlink")
    parser.add_argument(
        "--correlation",
        type=float,
        default=None,
        help="gyro correlation from p4slam-pair",
    )
    parser.add_argument("--force", action="store_true")
    parser.add_argument("--allow-missing-video", action="store_true")
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()

    try:
        manifest = merge_module.merge(
            args.phone,
            args.p4,
            out_root=args.out_root,
            name=args.name,
            mode=args.mode,
            force=args.force,
            correlation=args.correlation,
            require_video=not args.allow_missing_video,
        )
    except (FileNotFoundError, FileExistsError, ValueError) as exc:
        print(f"merge failed: {exc}", file=sys.stderr)
        return 1

    if args.json:
        print(json.dumps(manifest, indent=2))
        return 0

    root = Path(args.out_root).expanduser() / manifest["name"]
    links = sorted({entry["link"] for entry in manifest["files"]})
    print(f"merged {manifest['name']}")
    print(f"  phone <- {manifest['phone_dir']}")
    print(f"  p4    <- {manifest['p4_dir']}")
    suffix = ""
    if manifest["correlation"] is not None:
        verdict = "rigid" if manifest["rigid"] else "desk-side"
        suffix = f", correlation {manifest['correlation']:.3f} ({verdict})"
    print(f"  {len(manifest['files'])} files ({', '.join(links)}){suffix}")
    for warning in manifest["warnings"]:
        print(f"  WARNING: {warning}")
    print(f"\nnext: p4slam-pipeline {root} --stop-after clock")
    return 0

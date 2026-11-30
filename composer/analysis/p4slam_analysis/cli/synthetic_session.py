"""``p4slam-synthetic``: write a synthetic session for a hardware-free run."""

from __future__ import annotations

import argparse
from pathlib import Path

from .. import synthetic


def main() -> int:
    parser = argparse.ArgumentParser(
        description="generate a synthetic phone + P4 session"
    )
    parser.add_argument(
        "--out",
        type=Path,
        default=Path("synthetic_sessions"),
        help="parent directory (default: ./synthetic_sessions)",
    )
    parser.add_argument("--name", default=synthetic.DEFAULT_NAME)
    parser.add_argument(
        "--duration",
        type=float,
        default=30.0,
        help="session length in seconds (default: 30)",
    )
    parser.add_argument(
        "--offset-ms", type=float, default=75.0, help="P4 clock offset (default: 75 ms)"
    )
    parser.add_argument(
        "--drift-ppm",
        type=float,
        default=20.0,
        help="P4 clock rate error (default: 20 ppm)",
    )
    parser.add_argument(
        "--boot-ns",
        type=int,
        default=0,
        help="shift P4 stamps into a boot-relative base",
    )
    args = parser.parse_args()
    root = synthetic.generate_session(
        args.out,
        name=args.name,
        duration_s=args.duration,
        p4_offset_ns=int(round(args.offset_ms * 1e6)),
        p4_drift=args.drift_ppm * 1e-6,
        p4_boot_ns=args.boot_ns,
    )
    print(root)
    return 0

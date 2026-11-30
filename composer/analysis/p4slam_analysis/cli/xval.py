"""``p4slam-xval``: cross-check a GT stream against gyro strapdown."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from .. import gyroval, session


def main() -> int:
    parser = argparse.ArgumentParser(description="GT versus gyro-strapdown cross-check")
    parser.add_argument("session", type=Path)
    parser.add_argument("--imu", choices=("phone", "p4"), default="phone")
    parser.add_argument(
        "--imu-file", type=Path, default=None, help="explicit clock-mapped IMU CSV"
    )
    parser.add_argument("--gt", type=Path, default=None)
    parser.add_argument("--window-s", type=float, default=5.0)
    args = parser.parse_args()

    gt_path = args.gt or session.SessionPaths(args.session).gt_csv
    gt_ts, gt_q, _ = session.load_gt(gt_path)
    if args.imu_file is not None:
        mapped = session.load_vio_imu(args.imu_file)
        imu_ts, imu_gyro = mapped["ts_ntp_ns"], mapped["gyro"]
        source = str(args.imu_file)
    else:
        imu_ts, imu_gyro = gyroval.load_session_imu(args.session, args.imu)
        source = args.imu
    result = gyroval.evaluate(gt_ts, gt_q, imu_ts, imu_gyro, window_s=args.window_s)
    result["gt"] = str(gt_path)
    result["imu_source"] = source
    print(json.dumps(result, indent=2))
    return 0

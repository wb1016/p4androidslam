"""``p4slam-static-init-sim``: replay the VIO static-init decision offline.

A VIO run can be expensive and nondeterministic, while the decision that
determines whether its world frame is trustworthy is made in the first seconds.
This tool replays the front-end's interval screen and window policy against
``composer/vio_imu.csv`` so a session can be judged before the run.
"""

from __future__ import annotations

import argparse
import json
import re
from pathlib import Path

import numpy as np

from .. import session

ANGLE_THRESHOLD_DEG = 2.0
LENGTH_THRESHOLD_M = 0.05
MIN_STATIC_S = 0.5

DEFAULT_POLICY = {
    "max_window_rotation_deg": 1.0,
    "max_mean_rate_dps": 1.0,
    "max_accel_deviation": 1.0,
    "timeout_s": 5.0,
}


def load_policy(path: Path) -> dict:
    """Read the float fields of ``StaticInitPolicy`` from a C++ header."""
    text = Path(path).read_text()
    values = {}
    for name in DEFAULT_POLICY:
        match = re.search(rf"float\s+{re.escape(name)}\s*=\s*([-+0-9.eEf]+)\s*;", text)
        if not match:
            continue
        values[name] = float(match.group(1).rstrip("f"))
    missing = [name for name in DEFAULT_POLICY if name not in values]
    if missing:
        raise ValueError(f"could not parse {path}: missing {missing}")
    return values


def _mean_rate(sum_gyro: np.ndarray, count: int) -> float:
    return float(np.linalg.norm(sum_gyro / count) * 180.0 / np.pi) if count else 0.0


def replay(
    vio_imu_csv: Path,
    *,
    fps: float,
    gravity: float,
    max_rot_deg: float,
    max_rate_dps: float,
    max_accel_dev_ms2: float,
    timeout_s: float,
    min_static_s: float = MIN_STATIC_S,
    angle_thrd_deg: float = ANGLE_THRESHOLD_DEG,
    length_thrd_m: float = LENGTH_THRESHOLD_M,
    t_ref_ns: int | None = None,
) -> dict:
    """Replay the static-init accumulation and decision."""
    data = session.load_vio_imu(vio_imu_csv)
    ts = data["ts_ntp_ns"]
    omega = np.asarray(data["gyro"], dtype=np.float64) * (np.pi / 180.0)
    accel = np.asarray(data["accel"], dtype=np.float64) * gravity
    n = ts.size
    if n == 0:
        raise ValueError("empty VIO IMU stream")
    dt = np.empty(n)
    dt[:-1] = np.diff(ts) * 1e-9
    dt[-1] = dt[-2] if n > 1 else 1.0 / 1600.0

    t0 = int(ts[0])
    first_frame = int(t_ref_ns) if t_ref_ns is not None else t0
    first_frame = min(first_frame, t0)
    n_frames = int((ts[-1] - first_frame) * 1e-9 * fps) + 2
    frames = first_frame + np.arange(0, n_frames) * 1e9 / fps

    sum_gyro = np.zeros(3)
    sum_accel = np.zeros(3)
    accumulated_s = 0.0
    rotation_deg = 0.0
    count = 0
    verdict = None

    low = 0
    for frame_index in range(1, frames.size):
        high = int(np.searchsorted(ts, frames[frame_index], side="right"))
        batch = slice(low, high)
        low = high
        stamps, rates, specific_force, steps = (
            ts[batch],
            omega[batch],
            accel[batch],
            dt[batch],
        )
        if stamps.size == 0:
            if (frames[frame_index] - first_frame) * 1e-9 >= timeout_s and count == 0:
                verdict = ("commit-unverified", frame_index, 0.0, 0.0, 0.0, 0.0)
                break
            continue

        angle = np.zeros(3)
        velocity = np.zeros(3)
        displacement = np.zeros(3)
        for index in range(stamps.size):
            magnitude = np.linalg.norm(specific_force[index])
            residual = specific_force[index] - gravity * (
                specific_force[index] / magnitude
            )
            angle += steps[index] * rates[index]
            velocity += steps[index] * residual
            displacement += steps[index] * velocity + 0.5 * steps[index] ** 2 * residual
        interval_static = (
            np.linalg.norm(angle) * 180.0 / np.pi < angle_thrd_deg
            and np.linalg.norm(displacement) < length_thrd_m
        )
        elapsed = max(0.0, float((frames[frame_index] - first_frame) * 1e-9))

        if interval_static:
            sum_gyro += rates.sum(axis=0)
            sum_accel += specific_force.sum(axis=0)
            accumulated_s += float(steps.sum())
            count += int(stamps.size)
            rotation_deg += float(np.linalg.norm(angle) * 180.0 / np.pi)

        if not interval_static:
            if elapsed >= timeout_s:
                verdict = (
                    "commit-unverified",
                    frame_index,
                    elapsed,
                    accumulated_s,
                    rotation_deg,
                    _mean_rate(sum_gyro, count),
                )
                break
            sum_gyro[:] = 0.0
            sum_accel[:] = 0.0
            accumulated_s = 0.0
            rotation_deg = 0.0
            count = 0
            continue
        if count == 0 or accumulated_s < min_static_s:
            continue
        mean_rate = _mean_rate(sum_gyro, count)
        mean_accel = float(np.linalg.norm(sum_accel / count))
        passes = (
            rotation_deg <= max_rot_deg
            and mean_rate <= max_rate_dps
            and abs(mean_accel - gravity) <= max_accel_dev_ms2
        )
        if passes:
            verdict = (
                "commit",
                frame_index,
                elapsed,
                accumulated_s,
                rotation_deg,
                mean_rate,
            )
            break
        if elapsed >= timeout_s:
            verdict = (
                "commit-unverified",
                frame_index,
                elapsed,
                accumulated_s,
                rotation_deg,
                mean_rate,
            )
            break
        sum_gyro[:] = 0.0
        sum_accel[:] = 0.0
        accumulated_s = 0.0
        rotation_deg = 0.0
        count = 0

    if verdict is None:
        verdict = (
            "no-decision",
            -1,
            0.0,
            accumulated_s,
            rotation_deg,
            _mean_rate(sum_gyro, count),
        )

    kind, frame, elapsed, window_s, window_rotation, rate = verdict
    reference = int(t_ref_ns) if t_ref_ns is not None else t0
    return {
        "verdict": kind,
        "frame": frame,
        "t_video_s": (
            round(float((frames[frame] - reference) * 1e-9), 3) if frame >= 0 else None
        ),
        "elapsed_s": round(elapsed, 3),
        "window_s": round(window_s, 4),
        "window_rot_deg": round(window_rotation, 4),
        "mean_rate_dps": round(rate, 4),
        "gates": {
            "max_window_rot_deg": max_rot_deg,
            "max_mean_rate_dps": max_rate_dps,
            "max_accel_dev_ms2": max_accel_dev_ms2,
            "timeout_s": timeout_s,
            "min_static_s": min_static_s,
            "angle_thrd_deg": angle_thrd_deg,
            "length_thrd_m": length_thrd_m,
        },
    }


def default_policy_path() -> Path:
    return Path(__file__).resolve().parents[3] / "src" / "rvio2" / "static_init.h"


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="replay the VIO static-init decision on a session"
    )
    parser.add_argument("session", type=Path)
    parser.add_argument("--fps", type=float, default=240.0)
    parser.add_argument("--gravity", type=float, default=9.81)
    parser.add_argument("--policy-file", type=Path, default=None)
    parser.add_argument("--policy-max-rot", type=float, default=None)
    parser.add_argument("--policy-max-rate", type=float, default=None)
    parser.add_argument("--policy-accel-dev", type=float, default=None)
    parser.add_argument("--policy-timeout", type=float, default=None)
    parser.add_argument("--static-time", type=float, default=None)
    parser.add_argument("--json", action="store_true")
    return parser


def main() -> int:
    args = build_parser().parse_args()
    policy_path = args.policy_file or default_policy_path()
    policy = dict(DEFAULT_POLICY)
    if policy_path.exists():
        policy = load_policy(policy_path)
    if args.policy_max_rot is not None:
        policy["max_window_rotation_deg"] = args.policy_max_rot
    if args.policy_max_rate is not None:
        policy["max_mean_rate_dps"] = args.policy_max_rate
    if args.policy_accel_dev is not None:
        policy["max_accel_deviation"] = args.policy_accel_dev
    if args.policy_timeout is not None:
        policy["timeout_s"] = args.policy_timeout
    static_time = MIN_STATIC_S if args.static_time is None else args.static_time

    t_ref_ns = None
    phone_meta = args.session / "phone" / "meta.json"
    if phone_meta.exists():
        value = int(json.loads(phone_meta.read_text()).get("video_start_utc_ns") or 0)
        t_ref_ns = value or None

    result = replay(
        args.session / "composer" / "vio_imu.csv",
        fps=args.fps,
        gravity=args.gravity,
        max_rot_deg=policy["max_window_rotation_deg"],
        max_rate_dps=policy["max_mean_rate_dps"],
        max_accel_dev_ms2=policy["max_accel_deviation"],
        timeout_s=policy["timeout_s"],
        min_static_s=static_time,
        t_ref_ns=t_ref_ns,
    )
    if args.json:
        print(json.dumps(result, indent=2))
    else:
        print(
            f"{args.session.name}: {result['verdict']} at "
            f"t={result['t_video_s']} s (window {result['window_s']} s, "
            f"{result['window_rot_deg']} deg, "
            f"{result['mean_rate_dps']} dps, "
            f"elapsed {result['elapsed_s']} s)"
        )
    return 0 if result["verdict"] == "commit" else 1

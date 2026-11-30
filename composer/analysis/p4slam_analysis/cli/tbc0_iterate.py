"""``p4slam-tbc0-iterate``: refine ``Camera.T_BC0`` from a completed run.

Two refinement sources are available:

- ``composer/t_bc0_online.json``: the estimator's own final extrinsic state;
- ``composer/t_bc0_refine.json``: the offline hand-eye cross-check.

The seeding math mirrors the estimator: a seed ``[R_ic | t_ic]`` becomes
``R_ci = R_ic^T`` and ``t_ci = -R_ci * t_ic``. The inverse conversion is
``R_ic = Rot(q_ci)^T`` and ``t_ic = -R_ic @ t_ci``.
"""

from __future__ import annotations

import argparse
import json
import re
from pathlib import Path

import numpy as np


def rot_to_mat(q_xyzw) -> np.ndarray:
    x, y, z, w = q_xyzw
    norm = np.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )


def mat_to_rot(rotation: np.ndarray) -> list[float]:
    """Matrix to ``(x, y, z, w)``, the estimator's internal order."""
    trace = np.trace(rotation)
    if trace > 0:
        scale = np.sqrt(trace + 1.0) * 2
        w = 0.25 * scale
        x = (rotation[2, 1] - rotation[1, 2]) / scale
        y = (rotation[0, 2] - rotation[2, 0]) / scale
        z = (rotation[1, 0] - rotation[0, 1]) / scale
    else:
        i = int(np.argmax(np.diag(rotation)))
        j, k = (i + 1) % 3, (i + 2) % 3
        scale = np.sqrt(1.0 + rotation[i, i] - rotation[j, j] - rotation[k, k]) * 2
        q = np.zeros(4)
        q[0] = (rotation[k, j] - rotation[j, k]) / scale
        q[1 + i] = 0.25 * scale
        q[1 + j] = (rotation[j, i] + rotation[i, j]) / scale
        q[1 + k] = (rotation[k, i] + rotation[i, k]) / scale
        x, y, z, w = q[1], q[2], q[3], q[0]
    return [float(x), float(y), float(z), float(w)]


def read_t_bc0_block(text: str) -> tuple[str, np.ndarray]:
    match = re.search(
        r"(Camera\.T_BC0: !!opencv-matrix\n.*?data: \[)([^\]]*)(\])", text, re.DOTALL
    )
    if not match:
        raise ValueError("Camera.T_BC0 block not found in settings")
    values = [float(value) for value in match.group(2).split(",")]
    if len(values) != 16:
        raise ValueError(f"T_BC0 data has {len(values)} values, expected 16")
    return match.group(0), np.array(values).reshape(4, 4)


def write_t_bc0_block(text: str, block: str, transform: np.ndarray) -> str:
    values = ", ".join("%.9g" % value for value in transform.reshape(-1))
    new_block = re.sub(r"data: \[[^\]]*\]", f"data: [ {values} ]", block, count=1)
    return text.replace(block, new_block, 1)


def seed_from_online(old_transform: np.ndarray, online: dict) -> np.ndarray:
    """Next seed from the estimator's refined ``q_ci`` and ``t_ci``."""
    rotation = rot_to_mat(online["q_ci_xyzw"]).T
    translation_ci = np.asarray(online["t_ci"], dtype=np.float64)
    translation_ic = -rotation @ translation_ci
    out = np.eye(4)
    out[:3, :3] = rotation
    out[:3, 3] = translation_ic
    return out


def rotate_by_refine(old_transform: np.ndarray, refine: dict) -> np.ndarray:
    """Absorb the hand-eye frame deviation into the seed rotation."""
    q = np.asarray(refine["q_x"], dtype=np.float64)
    rotation_x = rot_to_mat([q[1], q[2], q[3], q[0]])
    out = old_transform.copy()
    out[:3, :3] = rotation_x @ old_transform[:3, :3]
    return out


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="refine Camera.T_BC0 for the next VIO run"
    )
    parser.add_argument("--settings", type=Path, required=True)
    parser.add_argument("--online", type=Path, help="t_bc0_online.json from a run")
    parser.add_argument(
        "--refine", type=Path, help="t_bc0_refine.json from the hand-eye stage"
    )
    parser.add_argument("--rotate-by-refine", action="store_true")
    parser.add_argument("--out", type=Path, required=True)
    return parser


def main() -> int:
    args = build_parser().parse_args()
    if not args.online and not (args.rotate_by_refine and args.refine):
        raise SystemExit("need --online, or --rotate-by-refine with --refine")

    text = args.settings.read_text()
    block, old_transform = read_t_bc0_block(text)
    if args.online:
        online = json.loads(args.online.read_text())
        new_transform = seed_from_online(old_transform, online)
        source = str(args.online)
    else:
        refine = json.loads(args.refine.read_text())
        deviation = refine.get("deviation_from_identity_deg", 0.0)
        print(f"hand-eye deviation from identity: {deviation:.3f} deg")
        if deviation < 0.05:
            print("already close to identity - leaving the seed unchanged")
            new_transform = old_transform
        else:
            new_transform = rotate_by_refine(old_transform, refine)
        source = str(args.refine)

    args.out.write_text(write_t_bc0_block(text, block, new_transform))
    print(f"seed source: {source}")
    print(f"R seed:\n{new_transform[:3, :3]}")
    print(f"t seed: {new_transform[:3, 3]}")
    print(f"wrote {args.out} - run p4-vio with --settings {args.out}")
    return 0

"""``p4slam-tbc0-measure``: seed ``Camera.T_BC0`` from a mount measurement.

The transform is ``[R_ic | t_ic]``:

- ``R_ic`` maps camera-frame vectors into the IMU frame; its columns are the
  camera axes expressed in IMU coordinates.
- ``t_ic`` is the camera optical centre in the IMU frame, in metres.

The tool accepts either a signed axis mapping (the usual case) or roll/pitch/
yaw, and either a bench reading of where the IMU sits in camera coordinates or
``t_ic`` directly. It writes both ``Camera.T_BC0`` and ``Camera.T_BC0_GT`` so
the same measurement works with the calibration freeze on or off.
"""

from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path

import numpy as np

_AXIS = {
    "x": np.array([1.0, 0.0, 0.0]),
    "y": np.array([0.0, 1.0, 0.0]),
    "z": np.array([0.0, 0.0, 1.0]),
}


def parse_axis(spec: str) -> np.ndarray:
    text = spec.strip().lower()
    sign = -1.0 if text.startswith("-") else 1.0
    name = text.lstrip("+-")
    if name not in _AXIS:
        raise ValueError(f"cannot read axis {spec!r}: expected e.g. '+x'")
    return sign * _AXIS[name]


def rotation_from_axes(x, y, z) -> np.ndarray:
    """Columns are the camera axes in IMU coordinates."""
    x, y, z = (np.asarray(value, dtype=float) for value in (x, y, z))
    rotation = np.column_stack([x, y, z])
    if not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-9):
        raise ValueError(f"camera axes are not orthonormal:\n{rotation}")
    if not np.allclose(np.cross(x, y), z, atol=1e-9):
        raise ValueError(
            "camera axes are LEFT-handed (x cross y != z) - one sign is "
            f"wrong: x={x.tolist()} y={y.tolist()} z={z.tolist()}"
        )
    return rotation


def rpy_matrix(roll_deg: float, pitch_deg: float, yaw_deg: float) -> np.ndarray:
    """``Rz(yaw) * Ry(pitch) * Rx(roll)`` in degrees."""
    roll, pitch, yaw = np.radians([roll_deg, pitch_deg, yaw_deg])
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def build_transform(rotation: np.ndarray, translation_mm: np.ndarray) -> np.ndarray:
    transform = np.eye(4)
    transform[:3, :3] = rotation
    transform[:3, 3] = np.asarray(translation_mm, dtype=float) / 1e3
    return transform


def t_ic_from_imu_in_camera(rotation: np.ndarray, position_mm) -> np.ndarray:
    """Convert "where the IMU sits in camera coordinates" to ``t_ic``."""
    position = np.asarray(position_mm, dtype=float)
    if position.shape != (3,):
        raise ValueError(f"expected 3 values in mm, got {position_mm!r}")
    return -(np.asarray(rotation, dtype=float) @ position)


def write_t_bc0_blocks(text: str, transform: np.ndarray) -> str:
    """Rewrite the data line of both ``Camera.T_BC0`` blocks."""
    values = ", ".join("%.9g" % value for value in transform.reshape(-1))
    out = text
    for key in ("Camera.T_BC0", "Camera.T_BC0_GT"):
        match = re.search(
            rf"({re.escape(key)}: !!opencv-matrix\n.*?data: \[)([^\]]*)(\])",
            out,
            re.DOTALL,
        )
        if not match:
            raise ValueError(f"{key} block not found in settings")
        out = (
            out[: match.start()]
            + match.group(1)
            + f" {values} "
            + match.group(3)
            + out[match.end() :]
        )
    return out


def set_use_ground_truth_calib(text: str, value: int) -> str:
    new_text, replacements = re.subn(
        r"^INI\.UseGroundTruthCalib: \d",
        f"INI.UseGroundTruthCalib: {int(value)}",
        text,
        count=1,
        flags=re.MULTILINE,
    )
    if replacements != 1:
        raise ValueError("INI.UseGroundTruthCalib line not found in settings")
    return new_text


def describe(transform: np.ndarray) -> str:
    rotation, translation = transform[:3, :3], transform[:3, 3]
    lines = ["R_ic (camera axes as columns, in IMU coordinates):"]
    for index, name in enumerate("xyz"):
        column = rotation[:, index]
        dominant_index = int(np.argmax(np.abs(column)))
        dominant = "xyz"[dominant_index]
        flipped = column[dominant_index] < 0
        lines.append(
            f"  camera {name}_c -> {column[0]:+.3f} i + {column[1]:+.3f} j + "
            f"{column[2]:+.3f} k  (mostly {dominant.upper()}"
            f"{', FLIPPED' if flipped else ''})"
        )
    lines.append(
        f"t_ic: {translation[0] * 1e3:+.1f}, {translation[1] * 1e3:+.1f}, "
        f"{translation[2] * 1e3:+.1f} mm "
        f"(baseline {np.linalg.norm(translation) * 1e3:.1f} mm)"
    )
    return "\n".join(lines)


def parse_triple(spec: str, flag: str) -> np.ndarray:
    try:
        values = np.array([float(value) for value in spec.split(",")])
    except ValueError as exc:
        raise SystemExit(f"{flag} must be X,Y,Z in mm (got {spec!r})") from exc
    if values.shape != (3,):
        raise SystemExit(f"{flag} must have 3 values (got {spec!r})")
    return values


def join_negative_values(argv: list[str]) -> list[str]:
    """Turn ``--cam-y -x`` into ``--cam-y=-x`` before argparse sees it."""
    options = (
        "--cam-x",
        "--cam-y",
        "--cam-z",
        "--rpy-deg",
        "--t-ic-mm",
        "--imu-in-camera-mm",
    )
    out: list[str] = []
    index = 0
    while index < len(argv):
        argument = argv[index]
        if (
            argument in options
            and index + 1 < len(argv)
            and argv[index + 1]
            and argv[index + 1][0] == "-"
        ):
            out.append(f"{argument}={argv[index + 1]}")
            index += 2
        else:
            out.append(argument)
            index += 1
    return out


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="seed Camera.T_BC0 from a mechanical measurement"
    )
    parser.add_argument("--settings", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--cam-x", help="camera x axis as a signed IMU axis")
    parser.add_argument("--cam-y", help="camera y axis as a signed IMU axis")
    parser.add_argument("--cam-z", help="camera z axis (optical axis)")
    parser.add_argument("--rpy-deg", metavar="R,P,Y", help="roll,pitch,yaw in degrees")
    parser.add_argument(
        "--imu-in-camera-mm",
        metavar="X,Y,Z",
        help="IMU position relative to the camera, in camera "
        "coordinates (right, down, forward), mm",
    )
    parser.add_argument(
        "--t-ic-mm", metavar="X,Y,Z", default=None, help="t_ic already in the IMU frame"
    )
    parser.add_argument(
        "--use-ground-truth-calib",
        action="store_true",
        help="set INI.UseGroundTruthCalib: 1",
    )
    parser.add_argument("--dry-run", action="store_true")
    return parser


def main() -> int:
    args = build_parser().parse_args(join_negative_values(sys.argv[1:]))

    axes = [args.cam_x, args.cam_y, args.cam_z]
    has_axes = any(axes)
    if has_axes and not all(axes):
        raise SystemExit("give all three of --cam-x/--cam-y/--cam-z, or none")
    if has_axes == bool(args.rpy_deg):
        raise SystemExit(
            "need exactly one rotation source: --cam-x/-y/-z or --rpy-deg R,P,Y"
        )
    if has_axes:
        rotation = rotation_from_axes(
            parse_axis(args.cam_x), parse_axis(args.cam_y), parse_axis(args.cam_z)
        )
        source = f"axes {args.cam_x} {args.cam_y} {args.cam_z}"
    else:
        roll, pitch, yaw = (float(value) for value in args.rpy_deg.split(","))
        rotation = rpy_matrix(roll, pitch, yaw)
        source = f"rpy {args.rpy_deg} deg"

    if args.t_ic_mm is not None and args.imu_in_camera_mm:
        raise SystemExit("give either --imu-in-camera-mm or --t-ic-mm, not both")
    position_mm = None
    if args.imu_in_camera_mm:
        position_mm = parse_triple(args.imu_in_camera_mm, "--imu-in-camera-mm")
        translation_mm = t_ic_from_imu_in_camera(rotation, position_mm)
    elif args.t_ic_mm is not None:
        translation_mm = parse_triple(args.t_ic_mm, "--t-ic-mm")
    else:
        translation_mm = np.zeros(3)

    transform = build_transform(rotation, translation_mm)
    print(f"rotation source: {source}")
    if position_mm is not None:
        print(
            f"translation source: IMU at {position_mm[0]:+.1f}, "
            f"{position_mm[1]:+.1f}, {position_mm[2]:+.1f} mm in camera "
            "coordinates -> t_ic = -R_ic @ p"
        )
    print(describe(transform))
    if not np.any(translation_mm):
        print(
            "WARNING: translation assumed 0,0,0 (unmeasured) - measure the "
            "baseline when possible"
        )
    if args.use_ground_truth_calib:
        print("INI.UseGroundTruthCalib -> 1 (calibration pinned at this measurement)")

    if args.dry_run:
        print(f"dry run - would write {args.out}")
        return 0

    text = args.settings.read_text()
    out = write_t_bc0_blocks(text, transform)
    if args.use_ground_truth_calib:
        out = set_use_ground_truth_calib(out, 1)
    args.out.write_text(out)
    print(f"wrote {args.out} - run p4-vio with --settings {args.out}")
    return 0

#!/usr/bin/env python3
"""Hardware-free integration check for the composer pipeline.

The script generates a synthetic session with a known clock offset and drift,
runs the full analysis pipeline against a small VIO stub, and verifies that
every documented artifact exists and is structurally sound. The stub is not an
estimator: it follows the same command line and file contract as ``p4-vio`` so
the pipeline's process handling, acceptance gates, export, benchmark, and QA
stages are exercised end to end.

Run from a checkout after installing the analysis package:

    python scripts/integration_synthetic.py

Pass ``--work DIR`` to keep the generated session and artifacts, or ``--vio
PATH`` to substitute a real ``p4-vio`` binary (the stub is used otherwise).
"""

from __future__ import annotations

import argparse
import json
import sys
import tempfile
from pathlib import Path

import numpy as np

from p4slam_analysis import pipeline, session, synthetic

STUB_SOURCE = '''#!@PYTHON@
import argparse
import json
from pathlib import Path

import numpy as np

parser = argparse.ArgumentParser()
parser.add_argument("--vio", required=True)
parser.add_argument("--settings", required=True)
parser.add_argument("--session", required=True)
parser.add_argument("--out", required=True)
parser.add_argument("--imu", required=True)
parser.add_argument("--video-t0-ns", type=int)
args = parser.parse_args()

stamps = np.loadtxt(args.imu, delimiter=",", skiprows=1, usecols=0)
stamps = stamps.astype(np.int64)[::10]
out = Path(args.out)
out.parent.mkdir(parents=True, exist_ok=True)
with out.open("w") as handle:
    handle.write("ts_ns,qw,qx,qy,qz,px,py,pz\\n")
    for stamp in stamps:
        handle.write(f"{int(stamp)},1,0,0,0,0,0,0\\n")

sidecar = out.parent
(sidecar / "vio_init.json").write_text(json.dumps({
    "attempted": True,
    "static_ok": True,
    "disabled": False,
    "window_s": 1.0,
    "window_rot_deg": 0.2,
    "mean_rate_dps": 0.3,
    "accel_norm_ms2": 9.81,
    "elapsed_s": 1.0,
}))
(sidecar / "t_bc0_online.json").write_text(json.dumps({
    "t_ci_norm_m": 0.04,
    "td_s": 0.0,
    "q_ci_from_seed_deg": 0.5,
    "warnings": [],
}))
print(f"[rvio-frontend] stub poses={stamps.size}")
'''


def _check(condition: bool, message: str) -> None:
    if not condition:
        raise SystemExit(f"integration check failed: {message}")


def _write_stub(directory: Path) -> Path:
    path = directory / "vio_stub.py"
    path.write_text(STUB_SOURCE.replace("@PYTHON@", sys.executable))
    path.chmod(0o755)
    return path


def _read_json(path: Path) -> dict:
    _check(path.is_file(), f"missing {path}")
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError) as exc:
        raise SystemExit(f"integration check failed: {path}: {exc}") from exc


def _verify(root: Path, artifacts: dict) -> None:
    composer = root / "composer"
    for name in (
        "vio_imu.csv",
        "gt_orientation.csv",
        "acceptance.json",
        "benchmark.json",
        "qa_report.json",
    ):
        _check((composer / name).is_file(), f"pipeline did not write composer/{name}")

    vio = session.load_vio_imu(composer / "vio_imu.csv")
    _check(vio["ts_ntp_ns"].size > 1000, "vio_imu.csv has too few samples")
    _check(
        np.all(np.diff(vio["ts_ntp_ns"]) > 0),
        "vio_imu.csv timestamps are not strictly increasing",
    )
    _check(
        np.isfinite(vio["gyro"]).all() and np.isfinite(vio["accel"]).all(),
        "vio_imu.csv contains non-finite values",
    )

    gt_ts, gt_q, gt_pos = session.load_gt(composer / "gt_orientation.csv")
    _check(gt_ts.size > 100, "gt_orientation.csv has too few poses")
    _check(
        np.all(np.diff(gt_ts) > 0),
        "gt_orientation.csv timestamps are not strictly increasing",
    )
    _check(
        np.isfinite(gt_q).all() and np.isfinite(gt_pos).all(),
        "gt_orientation.csv contains non-finite values",
    )
    norms = np.linalg.norm(gt_q, axis=1)
    _check(
        np.all(np.abs(norms - 1.0) < 1e-3),
        "gt_orientation.csv quaternions are not unit length",
    )

    acceptance = _read_json(composer / "acceptance.json")
    _check(acceptance.get("ok") is True, f"acceptance gate failed: {acceptance}")
    _check(
        acceptance.get("gt_imu_source") == "p4",
        "acceptance did not record the P4 IMU as the GT source",
    )

    benchmark = _read_json(composer / "benchmark.json")
    for key in ("n_samples", "geodesic_abs_deg", "yaw_drift_deg_per_min"):
        _check(key in benchmark, f"benchmark.json is missing {key!r}")
    _check(benchmark["n_samples"] > 10_000, "benchmark used too few samples")

    report = _read_json(composer / "qa_report.json")
    _check(report.get("flags") == ["ok"], f"QA flags: {report.get('flags')}")
    _check("gt_error_floor" in report, "qa_report.json has no GT error floor")

    shards = sorted(composer.glob("dataset-*.npz"))
    _check(bool(shards), "no dataset shards were written")
    required = {"ts_ns", "gyro", "accel", "gt_quat", "vqf_quat", "valid"}
    total = 0
    for shard in shards:
        with np.load(shard) as data:
            _check(required <= set(data.files), f"{shard.name} is missing arrays")
            lengths = {name: data[name].shape[0] for name in required}
            _check(
                len(set(lengths.values())) == 1,
                f"{shard.name} arrays have different lengths",
            )
            _check(data["gt_quat"].shape[1:] == (4,), f"{shard.name} GT is not Nx4")
            _check(data["vqf_quat"].shape[1:] == (4,), f"{shard.name} VQF is not Nx4")
            total += lengths["ts_ns"]
    _check(artifacts.get("shards") == [str(path) for path in shards], "shard mismatch")


def main(argv: list[str] | None = None) -> int:
    here = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--work",
        type=Path,
        default=None,
        help="directory for the session and artifacts (default: a temporary one)",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=8.0,
        help="synthetic session length in seconds (default: 8)",
    )
    parser.add_argument(
        "--settings",
        type=Path,
        default=here / "composer" / "config" / "rvio2-p4slam.example.yaml",
        help="R-VIO2 settings file (default: the shipped example)",
    )
    parser.add_argument(
        "--vio",
        type=Path,
        default=None,
        help="real p4-vio binary; a stub is generated when omitted",
    )
    args = parser.parse_args(argv)

    _check(args.settings.is_file(), f"settings file not found: {args.settings}")

    if args.work is not None:
        work = args.work
        work.mkdir(parents=True, exist_ok=True)
        root = synthetic.generate_session(work, duration_s=args.duration)
        vio = args.vio if args.vio is not None else _write_stub(work)
        artifacts = pipeline.run(root, vio_binary=vio, settings=args.settings)
        _verify(root, artifacts)
        print(f"integration check passed: {root}")
        return 0

    with tempfile.TemporaryDirectory(prefix="p4slam-integration-") as temporary:
        work = Path(temporary)
        root = synthetic.generate_session(work, duration_s=args.duration)
        vio = args.vio if args.vio is not None else _write_stub(work)
        artifacts = pipeline.run(root, vio_binary=vio, settings=args.settings)
        _verify(root, artifacts)
    print("integration check passed: synthetic session, VIO stub, export, QA")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

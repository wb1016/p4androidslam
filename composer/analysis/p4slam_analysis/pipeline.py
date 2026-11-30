"""End-to-end composer pipeline for one session.

Stages, in order:

1. ingest: validate, repair crashed binary logs, checksum;
2. clock: acoustic seed, gyro cross-correlation, clock-mapped VIO IMU input;
3. VIO: run the R-VIO2 front-end and apply acceptance gates;
4. extrinsic: hand-eye cross-check between GT and the on-board filter;
5. export: resample onto the P4 sample grid and write dataset shards;
6. benchmark: yaw-drift-aware comparison;
7. QA: quality report.

Clock alignment runs before VIO because the estimator's IMU input is the P4
stream re-stamped onto the camera timeline. The phone IMU is only the bridge
between the two clock domains.

``stop_after`` cuts the run after a named stage. A clock-only cut is the right
choice for calibration sweeps: they are rigid but carry no excitation motion,
so a trajectory would have no evaluation value.
"""

from __future__ import annotations

import json
import subprocess
from pathlib import Path

import numpy as np

from . import acceptance, align, benchmark, clocks, export, qa, session, sync, video
from .resample import resample_quaternions

MAX_INTERP_GAP_S = 0.1
STAGES = ("ingest", "clock", "vio", "extrinsic", "export", "benchmark", "qa")


def run_vio_binary(
    session_dir: Path,
    vio_binary: Path,
    *,
    settings: Path,
    imu_path: Path | None = None,
    video_t0_ns: int | None = None,
    log_path: Path | None = None,
) -> Path:
    """Invoke ``p4-vio`` and return the produced GT path."""
    gt = session.SessionPaths(session_dir).gt_csv
    command = [
        str(vio_binary),
        "--vio",
        "rvio2",
        "--settings",
        str(settings),
        "--session",
        str(session_dir),
        "--out",
        str(gt),
    ]
    if imu_path is not None:
        command += ["--imu", str(imu_path)]
    if video_t0_ns:
        command += ["--video-t0-ns", str(int(video_t0_ns))]
    if log_path is None:
        subprocess.run(command, check=True)
    else:
        log_path = Path(log_path)
        log_path.parent.mkdir(parents=True, exist_ok=True)
        with log_path.open("w") as log:
            subprocess.run(command, check=True, stdout=log, stderr=subprocess.STDOUT)
    return gt


def _gt_floor(
    gt_ts, gt_q, *, p4: dict, p4_ts_common, gt_ts_common=None, fit
) -> dict | None:
    """Static-segment gravity floor in the GT's own body frame.

    The GT is the P4 IMU body, so the accelerometer must be the P4 one. The GT
    is stamped on the phone clock while the P4 streams are on the seeded
    common base: map the GT through the fitted clock model before comparing.
    """
    if gt_ts is None or fit is None:
        return None
    floor = qa.gt_error_floor(
        gt_ts_common if gt_ts_common is not None else gt_ts,
        gt_q,
        accel_ts_ntp_ns=p4_ts_common,
        accel_g=p4["accel"],
        gyro_ts_ntp_ns=p4_ts_common,
        gyro_dps=p4["gyro"],
    )
    if floor:
        floor["accel_source"] = "p4_imu"
    return floor


def _load_json(path: Path) -> dict | None:
    path = Path(path)
    if not path.exists():
        return None
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return None


def run(
    session_dir,
    *,
    vio_binary: Path | None = None,
    settings: Path | None = None,
    out_dir=None,
    grid_hz: float = 1600.0,
    stop_after: str | None = None,
    check_video: bool = True,
    reuse_gt: bool = False,
    enforce_gates: bool = True,
    allow_poor_video: bool = False,
    allow_bad_gt: bool = False,
    vio_log=None,
    position_policy: str = acceptance.POSITION_POLICY,
) -> dict:
    """Run the pipeline for one session and return the artifact map.

    ``settings`` is required whenever VIO has to run: the front-end has no
    fallback estimator, and the phone IMU is never a substitute for the P4
    ground-truth stream. ``reuse_gt=True`` is the only way to skip VIO when a
    GT already exists; the default reruns it.

    The pre-VIO gates screen the video. The post-VIO gates check the front-end
    log, the static-init window, the online camera-IMU estimate, the GT
    gravity floor, GT-versus-filter gravity, and GT continuity. A failure
    raises :class:`acceptance.SessionRejected` and moves the GT aside so it
    cannot be mistaken for accepted data. ``enforce_gates=False`` records the
    same numbers and continues.
    """
    if stop_after is not None and stop_after not in STAGES:
        raise ValueError(f"stop_after must be one of {STAGES} (got {stop_after!r})")
    last_stage = len(STAGES) - 1 if stop_after is None else STAGES.index(stop_after)

    def reached(stage: str) -> bool:
        return STAGES.index(stage) <= last_stage

    paths = session.SessionPaths(Path(session_dir))
    out = Path(out_dir) if out_dir else paths.composer_dir
    out.mkdir(parents=True, exist_ok=True)
    artifacts: dict = {}

    # 1. Ingest
    problems = session.validate(paths)
    if problems:
        raise ValueError("session validation failed: " + "; ".join(problems))
    repair = {"vqf_fused.bin": session.repair_bin(paths.p4_fused_bin)}
    if paths.p4_imu_bin.exists():
        repair["imu_raw.bin"] = session.repair_bin(paths.p4_imu_bin)
    p4_imu_path = paths.p4_imu()
    checksums = {
        str(path.relative_to(paths.root)): session.sha256(path)
        for path in (paths.phone_imu_csv, p4_imu_path, paths.p4_fused_bin)
    }
    artifacts["ingest"] = {"repair": repair, "sha256": checksums}

    video_summary = None
    if check_video and paths.phone_video.exists():
        try:
            video_summary = video.scan_summary(paths.phone_video)
        except Exception as exc:  # a bad video must not hide the report
            video_summary = {"error": str(exc)}
        artifacts["video_integrity"] = video_summary

    video_t0_ns = None
    if paths.phone_meta.exists():
        try:
            value = session.load_meta(paths.phone_meta).get("video_start_utc_ns")
            if value:
                video_t0_ns = int(value)
        except (OSError, ValueError, TypeError):
            video_t0_ns = None

    phone = session.load_phone_imu(paths.phone_imu_csv)
    phone_ts, ntp_repair = clocks.repair_ntp_steps(
        phone["ts_ntp_ns"], phone["ts_mono_ns"]
    )
    phone["ts_ntp_ns"] = phone_ts
    artifacts["ntp_step_repair"] = ntp_repair
    p4 = session.load_p4_imu(p4_imu_path)
    artifacts["p4_time_quality"] = p4.get("time_quality")
    fused_ts, fused_q = session.load_fused(paths.p4_fused_bin)
    p4_meta = session.load_meta(paths.p4_meta) if paths.p4_meta.exists() else None
    artifacts["p4_meta_watch"] = qa.watch_p4_meta(p4_meta) if p4_meta else None
    gyro_mask = phone["gyro_mask"]

    # 2. Clock alignment
    acoustic = None
    fit = None
    vio_imu_path = None
    p4_shift_ns = 0
    p4_ts_common = p4["ts_ns"]
    if reached("clock"):
        if paths.phone_meta.exists() and paths.p4_meta.exists():
            try:
                acoustic = sync.estimate_offset(
                    sync.acoustic_ties(paths.phone_meta, paths.p4_meta)
                )
            except ValueError:
                acoustic = None
        artifacts["acoustic_offset_ns"] = acoustic.offset_ns if acoustic else None
        seed_ns, seed_source = sync.coarse_offset_ns(paths.phone_meta, paths.p4_meta)
        p4_shift_ns = int(round(seed_ns))
        p4_ts_common = p4["ts_ns"] + p4_shift_ns
        fit = clocks.fit_clock_gyro(
            p4_ts_common,
            p4["gyro"],
            phone["ts_ntp_ns"][gyro_mask],
            phone["gyro"][gyro_mask],
            window_s=20.0,
            max_lag_s=1.0,
        )
        offset_raw_ns = fit.model.offset_ns - p4_shift_ns
        artifacts["clock"] = {
            "offset_ns": offset_raw_ns,
            "drift": fit.model.drift,
            "drift_ppm": fit.model.drift * 1e6,
            "rms_residual_ns": fit.rms_residual_ns,
            "seed_ns": p4_shift_ns,
            "seed_source": seed_source,
            "common_base": "phone/UTC (P4 stamps + seed_ns)",
        }
        p4_common = dict(p4, ts_ns=p4_ts_common)
        vio_imu_path = clocks.write_vio_imu(
            out / "vio_imu.csv", p4_common, fit.model, stamp_ns=p4["ts_ns"]
        )
        artifacts["vio_imu"] = str(vio_imu_path)

    # 3. VIO and acceptance
    gt_ts = gt_q = None
    gt_floor = None
    acceptance_result = None
    video_gate_result = None
    if reached("vio"):
        video_gate_result = acceptance.video_gate(video_summary)
        artifacts["video_gate"] = video_gate_result
        if enforce_gates and not allow_poor_video and not video_gate_result["ok"]:
            pre = acceptance.combine(video_gate_result)
            pre["gt_imu_source"] = None
            acceptance.write(out / "acceptance.json", pre)
            raise acceptance.SessionRejected(
                "VIO preflight rejected: "
                + "; ".join(video_gate_result.get("reasons", []))
            )

        existing_gt = paths.gt_csv.exists()
        ran_vio = not existing_gt or not reuse_gt
        gt_mode = "reused"
        if ran_vio:
            if vio_binary is None:
                raise FileNotFoundError(
                    f"{paths.gt_csv} "
                    f"{'exists but reuse_gt=False' if existing_gt else 'missing'}"
                    " and no vio_binary given (build composer/build/p4-vio, "
                    "or pass reuse_gt=True only for an accepted GT)"
                )
            if settings is None:
                raise ValueError(
                    "settings are required for a VIO run: the front-end has "
                    "no fallback estimator"
                )
            gt_mode = "rvio2"
            log_path = Path(vio_log) if vio_log else out / "vio_log.txt"
            artifacts["vio_log"] = str(log_path)
            artifacts["gt"] = str(
                run_vio_binary(
                    paths.root,
                    Path(vio_binary),
                    settings=Path(settings),
                    imu_path=vio_imu_path,
                    video_t0_ns=video_t0_ns,
                    log_path=log_path,
                )
            )
        else:
            artifacts["gt_reused"] = True
            artifacts["gt"] = str(paths.gt_csv)

        gt_ts, gt_q, gt_pos = session.load_gt(paths.gt_csv)
        gt_ts_common = fit.model.to_common(gt_ts) if fit is not None else gt_ts
        log_path = Path(artifacts.get("vio_log", out / "vio_log.txt"))
        log_text = log_path.read_text(errors="replace") if log_path.exists() else None
        n_frames = int(video_summary.get("frames", 0) or 0) if video_summary else None
        log_gate = acceptance.vio_log_gate(log_text, n_frames=n_frames or None)
        gt_floor = _gt_floor(
            gt_ts,
            gt_q,
            p4=p4,
            p4_ts_common=p4_ts_common,
            gt_ts_common=gt_ts_common,
            fit=fit,
        )
        floor_gate = acceptance.gt_floor_gate(gt_floor)
        vio_init = _load_json(paths.gt_csv.parent / "vio_init.json")
        init_gate = acceptance.vio_init_gate(vio_init)
        artifacts["vio_init"] = vio_init
        vio_calib = _load_json(paths.gt_csv.parent / "t_bc0_online.json")
        extrinsic_gate = acceptance.extrinsic_gate(vio_calib)
        artifacts["t_bc0_online"] = vio_calib
        gravity_offset = qa.gt_vqf_gravity_offset(
            gt_ts_common, gt_q, fused_ts + p4_shift_ns, fused_q
        )
        gravity_gate = acceptance.gt_gravity_gate(gravity_offset)
        artifacts["gt_gravity_offset"] = gravity_offset or None
        continuity = acceptance.gt_continuity(
            gt_ts, gt_q, gt_pos, position_policy=position_policy
        )
        acceptance_result = acceptance.combine(
            video_gate_result,
            log_gate,
            init_gate,
            extrinsic_gate,
            floor_gate,
            gravity_gate,
            continuity,
        )
        acceptance_result["gt_imu_source"] = "p4"
        acceptance_result["gt_mode"] = gt_mode
        acceptance_result["reused_gt"] = not ran_vio
        acceptance_result["position_policy"] = position_policy
        acceptance_result["position_reasons"] = list(
            continuity.get("position_reasons", [])
        )
        artifacts["acceptance"] = str(
            acceptance.write(out / "acceptance.json", acceptance_result)
        )
        artifacts["vio_log_gate"] = log_gate
        artifacts["vio_init_gate"] = init_gate
        artifacts["extrinsic_gate"] = extrinsic_gate
        artifacts["gt_floor_gate"] = floor_gate
        artifacts["gt_gravity_gate"] = gravity_gate
        artifacts["gt_continuity"] = continuity
        artifacts["gt_imu_source"] = "p4"

        reasons = (
            list(log_gate.get("reasons", []))
            + list(init_gate.get("reasons", []))
            + list(extrinsic_gate.get("reasons", []))
            + list(floor_gate.get("reasons", []))
            + list(gravity_gate.get("reasons", []))
            + list(continuity.get("reasons", []))
        )
        if enforce_gates and not allow_bad_gt and reasons:
            rejected = paths.gt_csv.with_name(paths.gt_csv.stem + ".rejected.csv")
            if paths.gt_csv.exists():
                paths.gt_csv.replace(rejected)
            artifacts["gt_rejected"] = str(rejected)
            raise acceptance.SessionRejected(
                "VIO output rejected (GT moved to "
                f"{rejected.name}): " + "; ".join(reasons)
            )

    # 4. Spatial alignment cross-check
    grid_ns = p4_ts_common
    gt_on_grid = fused_on_grid = valid = None
    if reached("extrinsic") and gt_ts is not None:
        gt_on_grid = resample_quaternions(
            gt_ts_common, gt_q, grid_ns, max_gap_s=MAX_INTERP_GAP_S
        )
        fused_on_grid = resample_quaternions(
            fused_ts + p4_shift_ns, fused_q, grid_ns, max_gap_s=MAX_INTERP_GAP_S
        )
        valid = np.isfinite(gt_on_grid).all(axis=1) & np.isfinite(fused_on_grid).all(
            axis=1
        )
        extrinsic = None
        if int(valid.sum()) > 100:
            q_x, q_y = align.estimate_extrinsic(
                gt_on_grid[valid],
                fused_on_grid[valid],
                t_ns=grid_ns[valid],
                max_pair_gap_ns=int(MAX_INTERP_GAP_S * 1e9),
            )
            extrinsic = {
                "q_x": q_x.tolist(),
                "q_y": q_y.tolist(),
                "deviation_from_identity_deg": float(
                    align.geodesic_error_deg(q_x, np.array([1.0, 0, 0, 0]))
                ),
                "method": (
                    "hand-eye: GT versus on-board filter on the common "
                    "grid; both describe the P4 IMU body, so q_x should "
                    "be close to identity"
                ),
                "iterate": (
                    "p4slam-tbc0-iterate turns this, or the front-"
                    "end's t_bc0_online.json, into the next seed"
                ),
            }
            (out / "t_bc0_refine.json").write_text(json.dumps(extrinsic, indent=2))
            artifacts["t_bc0_refine"] = str(out / "t_bc0_refine.json")
        artifacts["extrinsic"] = extrinsic

    # 5. Export shards
    if reached("export") and gt_on_grid is not None:
        shard_paths = export.export_shards(
            out,
            "dataset",
            fmt="npz",
            ts_ns=grid_ns,
            gyro=p4["gyro"],
            accel=p4["accel"],
            gt_quat=gt_on_grid,
            vqf_quat=fused_on_grid,
            valid=valid,
        )
        artifacts["shards"] = [str(path) for path in shard_paths]

    # 6. Benchmark
    if reached("benchmark") and gt_on_grid is not None:
        report = benchmark.compare(fused_on_grid, gt_on_grid, grid_ns, valid=valid)
        report["session"] = paths.root.name
        (out / "benchmark.json").write_text(json.dumps(report, indent=2))
        artifacts["benchmark"] = str(out / "benchmark.json")

    # 7. QA
    stream_dict = {
        "p4_imu": p4_ts_common,
        "phone_imu": phone["ts_ntp_ns"][gyro_mask],
    }
    if gt_ts is not None:
        stream_dict["gt"] = gt_ts.astype(np.float64)
    report = qa.qa_report(
        clock_fit=fit,
        clock_offset_ns=(None if fit is None else fit.model.offset_ns - p4_shift_ns),
        acoustic=acoustic,
        gt_floor=gt_floor,
        time_quality=p4.get("time_quality"),
        p4_meta=p4_meta,
        video_integrity=video_summary,
        streams=stream_dict,
        acceptance=acceptance_result,
        vio_calib=(
            _load_json(paths.gt_csv.parent / "t_bc0_online.json")
            if acceptance_result is not None
            else None
        ),
    )
    if ntp_repair.get("detected"):
        report["ntp_step_repair"] = ntp_repair
        message = (
            f"NTP stepped mid-session ({ntp_repair['step_ns'] / 1e6:.1f} ms) "
            "- ts_ntp rebuilt from monotonic + best offset"
        )
        report["flags"] = (
            [message] if report["flags"] == ["ok"] else report["flags"] + [message]
        )
    artifacts["qa"] = str(qa.write_report(report, out / "qa_report.json"))
    if stop_after is not None:
        artifacts["stopped_after"] = stop_after
    return artifacts

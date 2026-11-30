"""Acceptance gates around the expensive VIO run.

The gates answer two questions before a trajectory is treated as ground truth:

- can the scene support monocular tracking at all, and
- is the estimator's output physically plausible and internally consistent?

They cover the video texture screen, the front-end feature-loss log, the
static-initialization window, the online camera-IMU extrinsic, the GT gravity
floor, GT-versus-filter gravity agreement, and GT continuity. Each gate returns
a JSON-ready result with its numbers and thresholds, so a refusal is
diagnosable without rerunning anything.

Position jumps are recorded separately and, by default, do not reject an
orientation-only ground truth: the translation channel of a monocular
estimator can diverge while the attitude stays usable. ``position_policy``
selects the strict behavior.
"""

from __future__ import annotations

import json
import re
from pathlib import Path

import numpy as np

VIDEO_FRACTION_MAX = 0.10
VIDEO_RUN_MAX_S = 2.0

LOST_FRACTION_MAX = 0.05
LOST_RUN_MAX_S = 1.0

MAX_STEP_DEG = 20.0
MAX_POS_STEP_M = 0.25
MAX_GAP_S = 0.25
MAX_NONFINITE_FRACTION = 0.0

GT_FLOOR_MEDIAN_MAX_DEG = 2.0
GT_VQF_GRAVITY_MEDIAN_MAX_DEG = 15.0

EXTRINSIC_T_MAX_M = 0.2
EXTRINSIC_TD_MAX_S = 0.02
EXTRINSIC_SEED_DEG_MAX = 45.0

POSITION_POLICY = "flag"
POSITION_POLICIES = ("flag", "reject")

_LOST_RE = re.compile(r"lost all features")


class SessionRejected(RuntimeError):
    """A gate refused the session or its ground truth."""


def _longest_run(flags: np.ndarray) -> int:
    longest = current = 0
    for flag in flags:
        current = current + 1 if flag else 0
        longest = max(longest, current)
    return int(longest)


def _result(ok: bool, reasons: list[str], **data) -> dict:
    out = {"ok": bool(ok), **data}
    if reasons:
        out["reasons"] = reasons
    return out


def video_gate(
    summary: dict | None,
    *,
    fraction_max: float = VIDEO_FRACTION_MAX,
    run_max_s: float = VIDEO_RUN_MAX_S,
) -> dict:
    """Screen encoder integrity and scene texture before VIO starts."""
    if not summary:
        return _result(True, [], status="skipped", reason="no video summary")
    if summary.get("error"):
        return _result(
            False, [f"video scan failed: {summary['error']}"], status="error"
        )

    reasons: list[str] = []
    if summary.get("ok") is False:
        reasons.append(
            "video carries encoder artifacts "
            f"({summary.get('green_fraction', 0) * 100:.1f}% green, "
            f"{summary.get('black_fraction', 0) * 100:.1f}% black; first bad "
            f"frame {summary.get('first_bad_frame')})"
        )
    if summary.get("feature_ok") is None:
        return _result(
            not reasons,
            reasons,
            status="unavailable",
            reason="summary has no texture statistics",
        )

    fraction = float(summary.get("featureless_fraction", 0.0))
    longest = float(summary.get("featureless_longest_run_s", 0.0))
    if fraction > fraction_max:
        reasons.append(
            f"{fraction * 100:.1f}% of frames are feature-poor "
            f"(>{fraction_max * 100:.0f}% allowed; texture p10 "
            f"{summary.get('texture_p10', 0.0):.3f})"
        )
    if longest > run_max_s:
        reasons.append(
            f"feature-poor stretch lasts {longest:.1f} s (>{run_max_s:.1f} s allowed)"
        )
    return _result(
        not reasons,
        reasons,
        status="evaluated",
        frames=summary.get("frames"),
        featureless_fraction=fraction,
        featureless_longest_run_s=longest,
        texture_p10=summary.get("texture_p10"),
        thresholds={"fraction_max": fraction_max, "run_max_s": run_max_s},
    )


def vio_log_gate(
    text: str | None,
    *,
    n_frames: int | None = None,
    fps: float = 240.0,
    fraction_max: float = LOST_FRACTION_MAX,
    run_max_s: float = LOST_RUN_MAX_S,
) -> dict:
    """Measure feature-loss events in the front-end diagnostics."""
    if text is None:
        return _result(True, [], status="skipped", reason="no VIO log")
    lines = text.splitlines()
    flags = np.fromiter(
        (bool(_LOST_RE.search(line)) for line in lines), dtype=bool, count=len(lines)
    )
    events = int(flags.sum())
    longest_frames = _longest_run(flags)
    longest_s = longest_frames / fps if fps > 0 else 0.0
    fraction = (events / n_frames) if n_frames else None

    reasons: list[str] = []
    if fraction is not None and fraction > fraction_max:
        reasons.append(
            f"VIO lost all features on {fraction * 100:.1f}% of frames "
            f"(>{fraction_max * 100:.0f}% allowed)"
        )
    if longest_s > run_max_s:
        reasons.append(
            f"VIO lost all features for {longest_s:.1f} s continuously "
            f"(>{run_max_s:.1f} s allowed)"
        )
    return _result(
        not reasons,
        reasons,
        status="evaluated",
        lost_events=events,
        lost_fraction=fraction,
        longest_lost_run_frames=longest_frames,
        longest_lost_run_s=round(longest_s, 3),
        thresholds={"fraction_max": fraction_max, "run_max_s": run_max_s},
    )


def gt_floor_gate(
    floor: dict | None, *, median_max_deg: float = GT_FLOOR_MEDIAN_MAX_DEG
) -> dict:
    """Gate the static-segment gravity floor.

    A floor that cannot be evaluated because the session never stood still is
    recorded as ``inconclusive``, not as a pass: lack of evidence must not read
    as evidence of quality.
    """
    if not floor:
        return _result(True, [], status="skipped", reason="no GT floor")
    if "median_deg" not in floor:
        return _result(
            True,
            [],
            status="inconclusive",
            static_samples=floor.get("static_samples"),
            note=floor.get("note"),
            reason=floor.get("note") or "GT floor inconclusive",
        )
    median = float(floor["median_deg"])
    reasons: list[str] = []
    if median > median_max_deg:
        reasons.append(
            f"GT error floor median {median:.1f} deg > "
            f"{median_max_deg:.1f} deg - the attitude disagrees with gravity "
            "on static segments (smooth but gravity-wrong)"
        )
    return _result(
        not reasons,
        reasons,
        status="evaluated",
        static_samples=floor.get("static_samples"),
        median_deg=median,
        p90_deg=floor.get("p90_deg"),
        accel_source=floor.get("accel_source"),
        thresholds={"median_max_deg": median_max_deg},
    )


def vio_init_gate(init: dict | None) -> dict:
    """Refuse a world frame initialized from a moving window.

    The static window supplies both the gravity direction and the initial gyro
    bias. A window that accumulated rotation can pass every short interval
    check while baking its mean rate into the bias.
    """
    if not init:
        return _result(True, [], status="skipped", reason="no vio_init.json")
    if not init.get("attempted"):
        return _result(
            True, [], status="skipped", reason="the VIO never reached static init"
        )
    if init.get("disabled"):
        return _result(
            True, [], status="disabled", reason="static init disabled by configuration"
        )
    reasons: list[str] = []
    if not init.get("static_ok", True):
        reasons.append(
            "VIO initialized from a NON-static window "
            f"({float(init.get('window_rot_deg') or 0.0):.1f} deg of rotation, "
            f"|mean gyro| {float(init.get('mean_rate_dps') or 0.0):.1f} dps "
            f"over {float(init.get('window_s') or 0.0):.2f} s) - the world "
            "frame and initial gyro bias are untrustworthy"
        )
    return _result(
        not reasons,
        reasons,
        status="evaluated",
        static_ok=bool(init.get("static_ok", True)),
        window_s=init.get("window_s"),
        window_rot_deg=init.get("window_rot_deg"),
        mean_rate_dps=init.get("mean_rate_dps"),
        accel_norm_ms2=init.get("accel_norm_ms2"),
        elapsed_s=init.get("elapsed_s"),
    )


def extrinsic_gate(
    calib: dict | None,
    *,
    t_max_m: float = EXTRINSIC_T_MAX_M,
    td_max_s: float = EXTRINSIC_TD_MAX_S,
    seed_deg_max: float = EXTRINSIC_SEED_DEG_MAX,
) -> dict:
    """Gate the online camera-IMU extrinsic against the physical envelope.

    Translation norm is invariant under a rotation of the seed, so a wrong
    rotation cannot hide a translation divergence. A large angle from the seed
    while the estimate is otherwise stable means the seed is wrong, not that
    the threshold should be relaxed.
    """
    if not calib:
        return _result(True, [], status="skipped", reason="no t_bc0_online.json")
    numbers = {
        "t_ci_norm_m": calib.get("t_ci_norm_m"),
        "td_s": calib.get("td_s"),
        "q_ci_from_seed_deg": calib.get("q_ci_from_seed_deg"),
    }
    present = {key: value for key, value in numbers.items() if value is not None}
    if not present:
        warnings = list(calib.get("warnings") or [])
        if warnings:
            return _result(
                False,
                [f"online extrinsic diverged: {warning}" for warning in warnings],
                status="evaluated",
                warnings=warnings,
            )
        return _result(
            True,
            [],
            status="skipped",
            reason="t_bc0_online.json carries no plausibility numbers",
        )

    reasons: list[str] = []
    translation = present.get("t_ci_norm_m")
    if translation is not None and float(translation) > t_max_m:
        reasons.append(
            f"online extrinsic |t_ci| = {float(translation):.3f} m exceeds the "
            f"physical camera-IMU mount envelope ({t_max_m:.1f} m) - the "
            "visual updates ran on an impossible extrinsic"
        )
    time_offset = present.get("td_s")
    if time_offset is not None and abs(float(time_offset)) > td_max_s:
        reasons.append(
            f"online time offset td = {float(time_offset) * 1e3:.1f} ms "
            f"exceeds {td_max_s * 1e3:.0f} ms - camera-IMU offset diverged"
        )
    seed_angle = present.get("q_ci_from_seed_deg")
    if seed_angle is not None and float(seed_angle) > seed_deg_max:
        reasons.append(
            f"q_ci moved {float(seed_angle):.1f} deg from the Camera.T_BC0 "
            f"seed (> {seed_deg_max:.0f} deg) - if the estimate is otherwise "
            "stable the seed is wrong, not the filter"
        )
    return _result(
        not reasons,
        reasons,
        status="evaluated",
        t_ci_norm_m=translation,
        td_s=time_offset,
        q_ci_from_seed_deg=seed_angle,
        thresholds={
            "t_max_m": t_max_m,
            "td_max_s": td_max_s,
            "seed_deg_max": seed_deg_max,
        },
    )


def gt_gravity_gate(
    offset: dict | None, *, median_max_deg: float = GT_VQF_GRAVITY_MEDIAN_MAX_DEG
) -> dict:
    """Gate yaw-free GT-versus-filter gravity agreement.

    This is the backstop for an inconclusive floor: it needs no stillness and
    only compares a roll/pitch-dependent direction.
    """
    if not offset or "median_deg" not in offset:
        return _result(True, [], status="skipped", reason="no VQF stream to compare")
    median = float(offset["median_deg"])
    reasons: list[str] = []
    if median > median_max_deg:
        reasons.append(
            f"GT gravity disagrees with the on-board filter by a median "
            f"{median:.1f} deg (> {median_max_deg:.1f} deg) - the GT world "
            "frame is not gravity-aligned "
            f"(first 10 s: {float(offset.get('first_10s_deg') or 0.0):.1f} deg)"
        )
    return _result(
        not reasons,
        reasons,
        status="evaluated",
        median_deg=median,
        p90_deg=offset.get("p90_deg"),
        first_10s_deg=offset.get("first_10s_deg"),
        samples=offset.get("samples"),
        thresholds={"median_max_deg": median_max_deg},
    )


def gt_continuity(
    ts_ns,
    quat,
    pos,
    *,
    max_step_deg: float = MAX_STEP_DEG,
    max_pos_step_m: float = MAX_POS_STEP_M,
    max_gap_s: float = MAX_GAP_S,
    max_nonfinite_fraction: float = MAX_NONFINITE_FRACTION,
    position_policy: str = POSITION_POLICY,
) -> dict:
    """Measure discontinuities between consecutive VIO poses."""
    if position_policy not in POSITION_POLICIES:
        raise ValueError(
            f"position_policy must be one of {POSITION_POLICIES} "
            f"(got {position_policy!r})"
        )
    ts = np.asarray(ts_ns, dtype=np.int64).reshape(-1)
    q = np.asarray(quat, dtype=np.float64).reshape(-1, 4)
    p = np.asarray(pos, dtype=np.float64).reshape(-1, 3)
    n = int(min(ts.size, q.shape[0], p.shape[0]))
    reasons: list[str] = []
    if n < 2:
        return _result(False, ["GT has fewer than 2 poses"], poses=n)
    ts, q, p = ts[:n], q[:n], p[:n]

    finite = np.isfinite(q).all(axis=1) & np.isfinite(p).all(axis=1)
    nonfinite_fraction = float((~finite).mean())
    if nonfinite_fraction > max_nonfinite_fraction:
        reasons.append(f"{nonfinite_fraction * 100:.2f}% of GT rows are non-finite")

    steps = np.diff(ts)
    if np.any(steps <= 0):
        reasons.append("GT timestamps are not strictly increasing")
    dt_s = steps.astype(np.float64) / 1e9
    gap_s = float(dt_s.max()) if dt_s.size else 0.0

    norm = np.linalg.norm(q, axis=1)
    if np.any(norm <= 0):
        reasons.append("GT contains a zero quaternion")
        qn = q / np.where(norm > 0, norm, 1.0)[:, None]
    else:
        qn = q / norm[:, None]
    dots = np.abs(np.einsum("ij,ij->i", qn[:-1], qn[1:]))
    attitude_steps = np.degrees(2.0 * np.arccos(np.clip(dots, 0.0, 1.0)))
    pair_finite = finite[:-1] & finite[1:]
    valid_steps = attitude_steps[pair_finite]
    max_step = float(valid_steps.max()) if valid_steps.size else 0.0
    flat_index = np.flatnonzero(pair_finite)
    step_index = int(flat_index[int(np.argmax(valid_steps))]) if valid_steps.size else 0
    max_rate = (
        float(np.max(valid_steps / np.maximum(dt_s[pair_finite], 1e-9)))
        if valid_steps.size
        else 0.0
    )

    position_steps = np.linalg.norm(np.diff(p, axis=0), axis=1)
    valid_position = position_steps[pair_finite]
    max_position = float(valid_position.max()) if valid_position.size else 0.0
    position_index = (
        int(flat_index[int(np.argmax(valid_position))]) if valid_position.size else 0
    )

    if max_step > max_step_deg:
        at_s = (ts[step_index + 1] - ts[0]) / 1e9
        reasons.append(
            f"GT attitude jumps {max_step:.1f} deg in one frame at "
            f"{at_s:.1f} s (>{max_step_deg:.0f} deg allowed)"
        )
    position_reasons: list[str] = []
    if max_position > max_pos_step_m:
        at_s = (ts[position_index + 1] - ts[0]) / 1e9
        position_reasons.append(
            f"GT position jumps {max_position:.2f} m in one frame at "
            f"{at_s:.1f} s (>{max_pos_step_m:.2f} m allowed)"
        )
    if position_policy == "reject":
        reasons += position_reasons
    if gap_s > max_gap_s:
        reasons.append(
            f"GT has a {gap_s:.2f} s timestamp gap (>{max_gap_s:.2f} s allowed)"
        )

    return _result(
        not reasons,
        reasons,
        position_policy=position_policy,
        position_reasons=position_reasons,
        poses=n,
        nonfinite_fraction=nonfinite_fraction,
        max_step_deg=max_step,
        max_step_rate_deg_s=max_rate,
        max_step_at_s=(
            round(float((ts[step_index + 1] - ts[0]) / 1e9), 3)
            if attitude_steps.size
            else None
        ),
        max_pos_step_m=max_position,
        max_pos_step_at_s=(
            round(float((ts[position_index + 1] - ts[0]) / 1e9), 3)
            if position_steps.size
            else None
        ),
        max_gap_s=gap_s,
        thresholds={
            "max_step_deg": max_step_deg,
            "max_pos_step_m": max_pos_step_m,
            "max_gap_s": max_gap_s,
            "max_nonfinite_fraction": max_nonfinite_fraction,
        },
    )


def combine(*gates: dict) -> dict:
    """Merge gate results into the acceptance document."""
    present = [gate for gate in gates if gate and gate.get("status") != "skipped"]
    reasons = [reason for gate in present for reason in gate.get("reasons", [])]
    return _result(
        all(gate.get("ok", True) for gate in present), reasons, gates=list(gates)
    )


def write(path: Path, data: dict) -> Path:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2, default=str))
    return path

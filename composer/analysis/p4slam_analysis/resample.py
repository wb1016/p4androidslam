"""Interpolation of vector and quaternion streams onto a common timeline."""

from __future__ import annotations

import numpy as np


def _ordered(t: np.ndarray, values: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    if t.size > 1 and np.any(np.diff(t) < 0):
        order = np.argsort(t, kind="stable")
        return t[order], values[order]
    return t, values


def resample_vector(
    t_src_ns: np.ndarray, values: np.ndarray, t_grid_ns: np.ndarray
) -> np.ndarray:
    """Linearly interpolate a scalar or vector stream onto the grid.

    Rows with any non-finite component are ignored. Grid points outside the
    source span are NaN.
    """
    t = np.asarray(t_src_ns, dtype=np.float64)
    values = np.asarray(values, dtype=np.float64)
    scalar = values.ndim == 1
    if scalar:
        values = values[:, None]
    finite = np.isfinite(values).all(axis=1) & np.isfinite(t)
    t, values = t[finite], values[finite]
    grid = np.asarray(t_grid_ns, dtype=np.float64)
    out = np.full((grid.size, values.shape[1]), np.nan)
    if t.size == 0:
        return out[:, 0] if scalar else out
    t, values = _ordered(t, values)
    inside = (grid >= t[0]) & (grid <= t[-1])
    if inside.any():
        out[inside] = np.column_stack(
            [
                np.interp(grid[inside], t, values[:, axis])
                for axis in range(values.shape[1])
            ]
        )
    return out[:, 0] if scalar else out


def quat_conj(q: np.ndarray) -> np.ndarray:
    out = np.array(q, dtype=np.float64, copy=True)
    out[..., 1:] *= -1.0
    return out


def quat_mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Hamilton product for scalar-first quaternions; broadcasts over heads."""
    a = np.asarray(a, dtype=np.float64)
    b = np.asarray(b, dtype=np.float64)
    aw, ax, ay, az = np.moveaxis(a, -1, 0)
    bw, bx, by, bz = np.moveaxis(b, -1, 0)
    return np.stack(
        [
            aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
        ],
        axis=-1,
    )


def slerp_pairs(q0: np.ndarray, q1: np.ndarray, u) -> np.ndarray:
    """Shortest-arc spherical interpolation between corresponding quaternions.

    ``q0`` and ``q1`` are ``(..., 4)``; ``u`` broadcasts against their leading
    dimensions. Nearly parallel pairs use normalized linear interpolation to
    avoid the vanishing sine denominator.
    """
    q0 = np.asarray(q0, dtype=np.float64)
    q1 = np.asarray(q1, dtype=np.float64)
    u = np.asarray(u, dtype=np.float64)
    q0 = q0 / np.linalg.norm(q0, axis=-1, keepdims=True)
    q1 = q1 / np.linalg.norm(q1, axis=-1, keepdims=True)
    dot = np.sum(q0 * q1, axis=-1)
    q1 = np.where((dot < 0.0)[..., None], -q1, q1)
    dot = np.abs(dot)
    theta = np.arccos(np.clip(dot, -1.0, 1.0))
    sine = np.sin(theta)
    near = dot > 0.9995
    safe = np.where(near | (sine == 0.0), 1.0, sine)
    w0 = np.where(near, 1.0 - u, np.sin((1.0 - u) * theta) / safe)
    w1 = np.where(near, u, np.sin(u * theta) / safe)
    out = w0[..., None] * q0 + w1[..., None] * q1
    return out / np.linalg.norm(out, axis=-1, keepdims=True)


def resample_quaternions(
    t_src_ns: np.ndarray,
    quats: np.ndarray,
    t_grid_ns: np.ndarray,
    *,
    max_gap_s: float | None = None,
) -> np.ndarray:
    """Slerp a quaternion stream onto the grid, NaN outside its span.

    When ``max_gap_s`` is given, a grid point bracketed by samples farther
    apart than that is NaN as well: interpolating across a dropout would
    fabricate an orientation.
    """
    t = np.asarray(t_src_ns, dtype=np.float64)
    q = np.asarray(quats, dtype=np.float64)
    if q.ndim != 2 or q.shape[1] != 4 or q.shape[0] != t.size:
        raise ValueError("quats must be (N, 4) matching t_src_ns")
    grid = np.asarray(t_grid_ns, dtype=np.float64)
    out = np.full((grid.size, 4), np.nan)
    if t.size < 2:
        return out
    t, q = _ordered(t, q)
    positions = np.flatnonzero((grid >= t[0]) & (grid <= t[-1]))
    # Chunking bounds the temporaries on a full-session 1.6 kHz grid.
    for start in range(0, positions.size, 1 << 18):
        selected = positions[start : start + (1 << 18)]
        stamp = grid[selected]
        index = np.clip(np.searchsorted(t, stamp) - 1, 0, t.size - 2)
        t0, t1 = t[index], t[index + 1]
        span = t1 - t0
        fraction = np.divide(stamp - t0, span, out=np.zeros_like(stamp), where=span > 0)
        interp = slerp_pairs(q[index], q[index + 1], fraction)
        if max_gap_s is not None:
            interp = np.where((span > max_gap_s * 1e9)[:, None], np.nan, interp)
        out[selected] = interp
    return out

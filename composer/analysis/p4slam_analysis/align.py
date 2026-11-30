"""Camera-to-IMU rotation estimation from two orientation streams.

Two orientation streams on the same rigid body differ by a constant frame
rotation and a constant world misalignment:

    q_b(t) = q_y * q_a(t) * q_x

Relative rotations between samples cancel ``q_y`` and leave the classic
hand-eye equation ``d_a * q_x = q_x * d_b``, solved as the smallest eigenvector
of the stacked matrix difference.
"""

from __future__ import annotations

import numpy as np

from .resample import quat_conj, quat_mul


def quat_to_mat(q: np.ndarray) -> np.ndarray:
    q = np.asarray(q, dtype=np.float64)
    q = q / np.linalg.norm(q)
    w, x, y, z = q
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )


def mat_to_quat(rotation: np.ndarray) -> np.ndarray:
    rotation = np.asarray(rotation, dtype=np.float64)
    trace = np.trace(rotation)
    if trace > 0:
        scale = np.sqrt(trace + 1.0) * 2.0
        q = np.array(
            [
                0.25 * scale,
                (rotation[2, 1] - rotation[1, 2]) / scale,
                (rotation[0, 2] - rotation[2, 0]) / scale,
                (rotation[1, 0] - rotation[0, 1]) / scale,
            ]
        )
    else:
        i = int(np.argmax(np.diag(rotation)))
        j, k = (i + 1) % 3, (i + 2) % 3
        scale = np.sqrt(1.0 + rotation[i, i] - rotation[j, j] - rotation[k, k]) * 2.0
        q = np.zeros(4)
        q[0] = (rotation[k, j] - rotation[j, k]) / scale
        q[1 + i] = 0.25 * scale
        q[1 + j] = (rotation[j, i] + rotation[i, j]) / scale
        q[1 + k] = (rotation[k, i] + rotation[i, k]) / scale
    return q / np.linalg.norm(q)


def _left_matrix(q: np.ndarray) -> np.ndarray:
    q = np.asarray(q, dtype=np.float64)
    w, x, y, z = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    matrix = np.empty((q.shape[0], 4, 4))
    matrix[:, 0] = np.stack([w, -x, -y, -z], axis=1)
    matrix[:, 1] = np.stack([x, w, -z, y], axis=1)
    matrix[:, 2] = np.stack([y, z, w, -x], axis=1)
    matrix[:, 3] = np.stack([z, -y, x, w], axis=1)
    return matrix


def _right_matrix(q: np.ndarray) -> np.ndarray:
    q = np.asarray(q, dtype=np.float64)
    w, x, y, z = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    matrix = np.empty((q.shape[0], 4, 4))
    matrix[:, 0] = np.stack([w, -x, -y, -z], axis=1)
    matrix[:, 1] = np.stack([x, w, z, -y], axis=1)
    matrix[:, 2] = np.stack([y, -z, w, x], axis=1)
    matrix[:, 3] = np.stack([z, y, -x, w], axis=1)
    return matrix


def relative_quaternions(quats: np.ndarray) -> np.ndarray:
    q = np.asarray(quats, dtype=np.float64)
    return quat_mul(quat_conj(q[:-1]), q[1:])


def average_quaternions(quats: np.ndarray) -> np.ndarray:
    q = np.asarray(quats, dtype=np.float64)
    if q.ndim == 1:
        return q / np.linalg.norm(q)
    signs = np.sign(q @ q[0])
    signs[signs == 0] = 1.0
    mean = (q * signs[:, None]).mean(axis=0)
    return mean / np.linalg.norm(mean)


def solve_hand_eye(
    rel_a: np.ndarray, rel_b: np.ndarray, *, chunk: int = 200_000
) -> np.ndarray:
    """Solve ``d_a * X = X * d_b`` for the unit quaternion X."""
    a = np.asarray(rel_a, dtype=np.float64)
    b = np.asarray(rel_b, dtype=np.float64)
    if a.shape != b.shape or a.ndim != 2 or a.shape[1] != 4:
        raise ValueError("rel_a and rel_b must both be (N, 4)")
    if a.shape[0] == 0:
        raise ValueError("need at least one relative-rotation pair")
    norm_a = np.linalg.norm(a, axis=1, keepdims=True)
    norm_b = np.linalg.norm(b, axis=1, keepdims=True)
    usable = (norm_a[:, 0] > 0) & (norm_b[:, 0] > 0)
    a, b = a[usable] / norm_a[usable], b[usable] / norm_b[usable]
    accumulator = np.zeros((4, 4))
    for start in range(0, a.shape[0], chunk):
        difference = _left_matrix(a[start : start + chunk]) - _right_matrix(
            b[start : start + chunk]
        )
        accumulator += np.einsum("nji,njk->ik", difference, difference)
    _, vectors = np.linalg.eigh(accumulator)
    x = vectors[:, 0]
    return x / np.linalg.norm(x)


def estimate_extrinsic(
    q_a: np.ndarray,
    q_b: np.ndarray,
    *,
    t_ns: np.ndarray | None = None,
    max_pair_gap_ns: int | None = None,
) -> tuple[np.ndarray, np.ndarray]:
    """Fit ``q_b = q_y * q_a * q_x``; returns ``(q_x, q_y)``.

    When timestamps and ``max_pair_gap_ns`` are supplied, consecutive samples
    farther apart than the limit are not paired: fitting across a dropout
    mixes unrelated rotation into the hand-eye solution.
    """
    a = np.asarray(q_a, dtype=np.float64)
    b = np.asarray(q_b, dtype=np.float64)
    if a.shape != b.shape:
        raise ValueError("q_a and q_b must have the same shape")
    n = a.shape[0]
    if n < 2:
        raise ValueError("need at least two paired orientations")
    first = np.arange(n - 1)
    if t_ns is not None and max_pair_gap_ns is not None:
        stamps = np.asarray(t_ns, dtype=np.int64)
        if stamps.shape != (n,):
            raise ValueError("t_ns must match the orientation arrays")
        first = first[(stamps[1:] - stamps[first]) <= max_pair_gap_ns]
        if first.size == 0:
            raise ValueError("no sample pairs within max_pair_gap_ns")
    second = first + 1
    rel_a = quat_mul(quat_conj(a[first]), a[second])
    rel_b = quat_mul(quat_conj(b[first]), b[second])
    q_x = solve_hand_eye(rel_a, rel_b)
    q_y = average_quaternions(quat_mul(quat_mul(b, quat_conj(q_x)), quat_conj(a)))
    return q_x, q_y


def geodesic_error_deg(q1: np.ndarray, q2: np.ndarray) -> float:
    """Angle of ``q1^-1 * q2`` in degrees, robust to norm noise near identity."""
    q1 = np.asarray(q1, dtype=np.float64)
    q2 = np.asarray(q2, dtype=np.float64)
    q1 = q1 / np.linalg.norm(q1)
    q2 = q2 / np.linalg.norm(q2)
    difference = quat_mul(quat_conj(q1), q2)
    w = float(np.clip(abs(difference[0]), 0.0, 1.0))
    return float(np.degrees(2.0 * np.arccos(w)))

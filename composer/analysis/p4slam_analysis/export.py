"""Dataset export as fixed-size shards.

NPZ is the always-available format. HDF5 is produced when ``h5py`` is
installed. Every stream is stored on the same timeline, so all input arrays
must have the same leading length; truncating silently would misalign them.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np


def export_npz(path: Path, **arrays) -> Path:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(path, **arrays)
    return path


def export_h5(path: Path, **arrays) -> Path:
    """Write an HDF5 file, with a clear error when h5py is missing."""
    try:
        import h5py
    except ImportError as exc:  # pragma: no cover - environment dependent
        raise RuntimeError(
            "h5py is not installed - install it or use the npz format"
        ) from exc
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with h5py.File(path, "w") as handle:
        for name, array in arrays.items():
            handle.create_dataset(name, data=np.asarray(array), compression="gzip")
    return path


def shard_indices(n: int, shard_size: int) -> list[tuple[int, int]]:
    """Half-open ``[start, end)`` ranges covering ``n`` samples."""
    return [(start, min(start + shard_size, n)) for start in range(0, n, shard_size)]


def export_shards(
    out_dir: Path, prefix: str, shard_size: int = 100_000, fmt: str = "npz", **arrays
) -> list[Path]:
    """Split equal-length arrays into shards named ``prefix-NNNN.ext``.

    Shards left by an earlier run with the same prefix are removed: a shorter
    rerun must not leave stale files for glob-based consumers to double-count.
    """
    if not arrays:
        raise ValueError("no arrays to export")
    lengths = {}
    for name, array in arrays.items():
        value = np.asarray(array)
        if value.ndim == 0:
            raise ValueError(f"array {name!r} is scalar; expected shape (N, ...)")
        lengths[name] = value.shape[0]
    if len(set(lengths.values())) != 1:
        raise ValueError(f"array length mismatch: {lengths}")
    n = next(iter(lengths.values()))

    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    for extension in ("npz", "h5"):
        for stale in out_dir.glob(f"{prefix}-*.{extension}"):
            stale.unlink()

    paths: list[Path] = []
    for index, (start, stop) in enumerate(shard_indices(n, shard_size)):
        part = {name: np.asarray(array)[start:stop] for name, array in arrays.items()}
        if fmt == "h5":
            path = export_h5(out_dir / f"{prefix}-{index:04d}.h5", **part)
        else:
            path = export_npz(out_dir / f"{prefix}-{index:04d}.npz", **part)
        paths.append(path)
    return paths

"""Session layout, binary-log ingest, and stream loaders.

A session is a directory with two device halves and a composer output area:

    {date}_{run}_{imu}/
        phone/    video_*.mp4, imu_raw.csv, meta.json
        p4/       imu_raw.bin, vqf_fused.bin, meta.json
        composer/ gt_orientation.csv and derived artifacts

The binary logs are the packed little-endian format documented in
``docs/dataset-format.md``. Every record carries a sequence number and a clean
finalization appends a footer with the record count. Ingest keeps the longest
complete, sequence-continuous prefix and can rewrite a crashed file into that
state.

All timestamps are integer nanoseconds. CSV timestamps are parsed as int64:
float64 has a ~256 ns spacing at UTC-epoch magnitudes, which would silently
quantize the data.
"""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np

FORMAT_VERSION = 1
HEADER_BYTES = 92
RAW_RECORD_BYTES = 44
FUSED_RECORD_BYTES = 32
FOOTER_BYTES = 16

RAW_MAGIC = b"P4RAW001"
FUSED_MAGIC = b"P4VQF001"
FOOTER_MAGIC = b"P4END001"

HEADER_DTYPE = np.dtype(
    [
        ("magic", "S8"),
        ("header_size", "<u4"),
        ("record_size", "<u4"),
        ("format_version", "<u2"),
        ("reserved0", "<u2"),
        ("start_ns", "<i8"),
        ("boundary_ns", "<i8"),
        ("odr_hz", "<u4"),
        ("time_base", "u1"),
        ("reserved1", "V3"),
        ("imu_name", "S16"),
        ("clock_source", "S16"),
        ("fw_version", "S16"),
    ]
)
RAW_RECORD_DTYPE = np.dtype(
    [
        ("seq", "<u4"),
        ("ts_ns", "<i8"),
        ("gyro_dps", "<f4", (3,)),
        ("accel_g", "<f4", (3,)),
        ("temp_c", "<f4"),
        ("flags", "u1"),
        ("reserved", "V3"),
    ]
)
FUSED_RECORD_DTYPE = np.dtype(
    [
        ("seq", "<u4"),
        ("ts_ns", "<i8"),
        ("quat", "<f4", (4,)),
        ("flags", "u1"),
        ("reserved", "V3"),
    ]
)
FOOTER_DTYPE = np.dtype([("magic", "S8"), ("record_count", "<u8")])

assert HEADER_DTYPE.itemsize == HEADER_BYTES
assert RAW_RECORD_DTYPE.itemsize == RAW_RECORD_BYTES
assert FUSED_RECORD_DTYPE.itemsize == FUSED_RECORD_BYTES
assert FOOTER_DTYPE.itemsize == FOOTER_BYTES

_RECORD_DTYPES = {RAW_MAGIC: RAW_RECORD_DTYPE, FUSED_MAGIC: FUSED_RECORD_DTYPE}

PHONE_IMU_COLUMNS = (
    "ts_ntp_ns",
    "ts_mono_ns",
    "ts_gps_ns",
    "gx_dps",
    "gy_dps",
    "gz_dps",
    "ax_g",
    "ay_g",
    "az_g",
)
P4_IMU_COLUMNS = (
    "ts_ns",
    "gx_dps",
    "gy_dps",
    "gz_dps",
    "ax_g",
    "ay_g",
    "az_g",
    "temp_c",
)
GT_COLUMNS = ("ts_ns", "qw", "qx", "qy", "qz", "px", "py", "pz")


@dataclass
class SessionPaths:
    root: Path

    @property
    def phone_dir(self) -> Path:
        return self.root / "phone"

    @property
    def p4_dir(self) -> Path:
        return self.root / "p4"

    @property
    def composer_dir(self) -> Path:
        return self.root / "composer"

    @property
    def phone_video(self) -> Path:
        # The filename records the camera mode the device actually selected,
        # so accept any video_*.mp4 rather than one fixed resolution.
        matches = sorted(self.phone_dir.glob("video_*.mp4"))
        return matches[0] if matches else self.phone_dir / "video_1280x720_240.mp4"

    @property
    def phone_imu_csv(self) -> Path:
        return self.phone_dir / "imu_raw.csv"

    @property
    def phone_meta(self) -> Path:
        return self.phone_dir / "meta.json"

    @property
    def p4_imu_bin(self) -> Path:
        return self.p4_dir / "imu_raw.bin"

    @property
    def p4_imu_csv(self) -> Path:
        return self.p4_dir / "imu_raw.csv"

    @property
    def p4_fused_bin(self) -> Path:
        return self.p4_dir / "vqf_fused.bin"

    @property
    def p4_meta(self) -> Path:
        return self.p4_dir / "meta.json"

    @property
    def gt_csv(self) -> Path:
        return self.composer_dir / "gt_orientation.csv"

    def p4_imu(self) -> Path:
        """Firmware binary when present, otherwise the converted CSV."""
        if self.p4_imu_bin.exists():
            return self.p4_imu_bin
        return self.p4_imu_csv


def sha256(path: Path, chunk: int = 1 << 20) -> str:
    digest = hashlib.sha256()
    with Path(path).open("rb") as handle:
        while block := handle.read(chunk):
            digest.update(block)
    return digest.hexdigest()


def _csv_dtype(columns: tuple[str, ...]) -> np.dtype:
    fields = [(name, "<i8" if name.startswith("ts_") else "<f8") for name in columns]
    return np.dtype(fields)


def _read_csv_table(
    path: Path, columns: tuple[str, ...], *, allow_empty_fields: bool = False
) -> np.ndarray:
    """Read a fixed-column CSV into a structured array.

    The fast C parser is used when every field is populated. The phone log
    interleaves gyro-only and accel-only rows, so its empty cells force the
    slower missing-value reader, which represents them as NaN.
    """
    dtype = _csv_dtype(columns)
    path = Path(path)
    if allow_empty_fields:
        table = np.genfromtxt(path, delimiter=",", names=True, dtype=dtype)
    else:
        try:
            table = np.loadtxt(path, delimiter=",", skiprows=1, dtype=dtype)
        except (ValueError, IndexError, TypeError):
            table = np.genfromtxt(path, delimiter=",", names=True, dtype=dtype)
    return np.atleast_1d(table)


def validate(session: SessionPaths) -> list[str]:
    """Structural problems that make the session unusable; empty means OK."""
    problems: list[str] = []
    for path in (
        session.phone_imu_csv,
        session.p4_fused_bin,
        session.phone_meta,
        session.p4_meta,
    ):
        if not path.exists():
            problems.append(f"missing file: {path}")
    if not session.p4_imu_bin.exists() and not session.p4_imu_csv.exists():
        problems.append(
            f"missing file: {session.p4_imu_bin} (or converted {session.p4_imu_csv})"
        )
    if session.phone_imu_csv.exists():
        with session.phone_imu_csv.open() as handle:
            header = handle.readline().strip().split(",")
        if tuple(header) != PHONE_IMU_COLUMNS:
            problems.append(f"bad header in {session.phone_imu_csv}: {header}")
    if session.p4_imu_csv.exists():
        with session.p4_imu_csv.open() as handle:
            header = handle.readline().strip().split(",")
        if tuple(header) != P4_IMU_COLUMNS:
            problems.append(f"bad header in {session.p4_imu_csv}: {header}")
    for path in (session.p4_imu_bin, session.p4_fused_bin):
        if path.exists():
            try:
                read_bin_header(path)
            except ValueError as exc:
                problems.append(f"bad binary log {path}: {exc}")
    return problems


# ---------------------------------------------------------------------------
# Timestamp sanitising
# ---------------------------------------------------------------------------


def deoverlap_indices(ts_ns: np.ndarray) -> tuple[np.ndarray, dict]:
    """Return a keep mask that makes a P4 timestamp stream single-coverage.

    Older firmware could re-anchor its sample grid backwards when the sensor
    FIFO overflowed, so a log may cover part of the wall clock twice. File
    order is then not time order, and normalizing by the total span inflates
    the apparent rate.

    The kept copy in an overlapped region is the one written after the
    re-anchor: those stamps were re-derived from the wall clock, while the
    earlier copy carries the accumulated displacement of the old grid.

    The quality dictionary is JSON-ready and deliberately reports both the
    stamps' own spacing (``stamp_rate_hz``) and the de-overlapped delivery
    rate (``effective_rate_hz``); ``naive_rate_hz`` exposes the inflated
    records-over-span artifact for diagnostics.
    """
    t = np.asarray(ts_ns, dtype=np.int64)
    n = int(t.size)
    quality = {
        "records": n,
        "backward_jumps": 0,
        "backward_jump_total_s": 0.0,
        "span_s": 0.0,
        "grid_span_s": 0.0,
        "duplicated_coverage_s": 0.0,
        "dropped_records": 0,
        "unique_coverage_s": 0.0,
        "stamp_rate_hz": 0.0,
        "naive_rate_hz": 0.0,
        "effective_rate_hz": 0.0,
        "note": "",
        "input_monotonic": True,
        "deoverlapped": False,
    }
    if n < 2:
        return np.ones(n, dtype=bool), quality

    steps = np.diff(t)
    backward = np.flatnonzero(steps < 0)
    positive = steps[steps > 0]
    grid_span_ns = int(positive.sum())
    span_ns = int(t.max() - t.min())
    median_step = float(np.median(positive)) if positive.size else 0.0

    quality.update(
        span_s=span_ns / 1e9,
        grid_span_s=grid_span_ns / 1e9,
        duplicated_coverage_s=max(0, grid_span_ns - span_ns) / 1e9,
        backward_jumps=int(backward.size),
        backward_jump_total_s=float(-steps[backward].sum() / 1e9),
        stamp_rate_hz=(1e9 / median_step if median_step > 0 else 0.0),
        naive_rate_hz=(n - 1) * 1e9 / span_ns if span_ns else 0.0,
        input_monotonic=bool(backward.size == 0),
    )

    keep = np.ones(n, dtype=bool)
    if backward.size:
        bounds = np.concatenate(([0], backward + 1, [n]))
        covered_until = int(t[0])
        dropped = 0
        duplicated_ns = 0
        for index in range(len(bounds) - 1):
            start, stop = int(bounds[index]), int(bounds[index + 1])
            segment = t[start:stop]
            if int(segment[0]) < covered_until:
                cut = start + int(np.searchsorted(segment, covered_until, side="right"))
                keep[start:cut] = False
                dropped += cut - start
                duplicated_ns += covered_until - int(segment[0])
            covered_until = max(covered_until, int(segment[-1]))
        quality.update(
            dropped_records=dropped,
            duplicated_coverage_s=duplicated_ns / 1e9,
            deoverlapped=True,
            note=(
                "records written before a backward re-anchor are displaced "
                "late by the old grid's lead; the re-stamped copy after the "
                "anchor is kept"
            ),
        )

    kept = t[keep]
    unique_ns = int(kept[-1] - kept[0]) if kept.size > 1 else 0
    quality["unique_coverage_s"] = unique_ns / 1e9
    quality["effective_rate_hz"] = (
        (int(keep.sum()) - 1) * 1e9 / unique_ns if unique_ns else 0.0
    )
    return keep, quality


def _sanitize(ts: np.ndarray, *arrays: np.ndarray):
    """Apply the keep mask and guarantee increasing stamps for downstream use."""
    keep, quality = deoverlap_indices(ts)
    kept_ts = np.asarray(ts)[keep]
    kept_arrays = [np.asarray(array)[keep] for array in arrays]
    if kept_ts.size > 1 and np.any(np.diff(kept_ts) < 0):
        order = np.argsort(kept_ts, kind="stable")
        kept_ts = kept_ts[order]
        kept_arrays = [array[order] for array in kept_arrays]
    return kept_ts, kept_arrays, quality


# ---------------------------------------------------------------------------
# Binary log parsing and repair
# ---------------------------------------------------------------------------


def read_bin_header(path: Path) -> np.void:
    """Parse and validate a FileHeader, raising ValueError when malformed."""
    with Path(path).open("rb") as handle:
        raw = handle.read(HEADER_BYTES)
    if len(raw) < HEADER_BYTES:
        raise ValueError(f"file shorter than a FileHeader ({len(raw)} B)")
    header = np.frombuffer(raw, dtype=HEADER_DTYPE, count=1)[0]
    magic = header["magic"].rstrip(b"\x00")
    if magic not in _RECORD_DTYPES:
        raise ValueError(f"bad magic {magic!r}")
    if int(header["header_size"]) != HEADER_BYTES:
        raise ValueError(f"bad header_size {int(header['header_size'])}")
    if int(header["record_size"]) != _RECORD_DTYPES[magic].itemsize:
        raise ValueError(f"bad record_size {int(header['record_size'])}")
    if int(header["format_version"]) != FORMAT_VERSION:
        raise ValueError(f"unsupported format_version {int(header['format_version'])}")
    return header


def _inspect_bin(path: Path) -> tuple[np.void, np.dtype, int, bool, int]:
    """Return (header, record dtype, good records, finalized, footer count)."""
    path = Path(path)
    header = read_bin_header(path)
    dtype = _RECORD_DTYPES[header["magic"].rstrip(b"\x00")]
    size = path.stat().st_size

    body = size - HEADER_BYTES
    finalized = False
    footer_count = 0
    if body >= FOOTER_BYTES:
        with path.open("rb") as handle:
            handle.seek(size - FOOTER_BYTES)
            footer = np.frombuffer(
                handle.read(FOOTER_BYTES), dtype=FOOTER_DTYPE, count=1
            )[0]
        if footer["magic"] == FOOTER_MAGIC:
            finalized = True
            footer_count = int(footer["record_count"])
            body -= FOOTER_BYTES

    complete = body // dtype.itemsize
    if complete == 0:
        return header, dtype, 0, finalized, footer_count

    records = np.memmap(
        path, dtype=dtype, mode="r", offset=HEADER_BYTES, shape=(complete,)
    )
    sequence = records["seq"].astype(np.uint64)
    expected = sequence[0] + np.arange(complete, dtype=np.uint64)
    broken = np.flatnonzero(sequence != expected)
    good = int(broken[0]) if broken.size else int(complete)
    del records
    return header, dtype, good, finalized, footer_count


def repair_bin(path: Path) -> dict:
    """Truncate a crashed log to its valid record set and report the change.

    A valid footer's record count is authoritative. If it claims more records
    than survive sequence validation, the file is inconsistent and the count
    is ignored. A valid footer is relocated after truncation so the repaired
    file stays finalized.
    """
    path = Path(path)
    header, dtype, good, finalized, footer_count = _inspect_bin(path)
    size = path.stat().st_size
    if finalized and footer_count <= good:
        keep_records = footer_count
        keep_footer = True
    else:
        keep_records = good
        keep_footer = False
    body_end = HEADER_BYTES + keep_records * dtype.itemsize
    end = body_end + (FOOTER_BYTES if keep_footer else 0)
    intact = (
        finalized and footer_count == keep_records and size == body_end + FOOTER_BYTES
    )
    dropped = 0 if intact else size - end
    if dropped:
        footer_bytes = b""
        if keep_footer:
            with path.open("rb") as handle:
                handle.seek(size - FOOTER_BYTES)
                footer_bytes = handle.read(FOOTER_BYTES)
        with path.open("r+b") as handle:
            handle.truncate(body_end)
            if footer_bytes:
                handle.seek(body_end)
                handle.write(footer_bytes)
    return {
        "records": keep_records,
        "finalized": intact,
        "dropped_bytes": dropped,
        "imu_name": header["imu_name"].rstrip(b"\x00").decode("ascii", "replace"),
    }


def _read_records(path: Path, dtype: np.dtype) -> np.ndarray:
    """Complete, sequence-continuous records without modifying the file."""
    _, _, good, finalized, footer_count = _inspect_bin(path)
    if finalized and footer_count <= good:
        good = footer_count
    if good == 0:
        return np.zeros(0, dtype=dtype)
    return np.array(
        np.memmap(Path(path), dtype=dtype, mode="r", offset=HEADER_BYTES, shape=(good,))
    )


# ---------------------------------------------------------------------------
# Stream loaders
# ---------------------------------------------------------------------------


def load_p4_raw(path: Path) -> dict:
    """Load ``imu_raw.bin`` into monotonic, single-coverage arrays."""
    records = _read_records(Path(path), RAW_RECORD_DTYPE)
    ts = records["ts_ns"].astype(np.int64)
    gyro = records["gyro_dps"].astype(np.float64)
    accel = records["accel_g"].astype(np.float64)
    temp = records["temp_c"].astype(np.float64)
    ts, (gyro, accel, temp), quality = _sanitize(ts, gyro, accel, temp)
    return {
        "ts_ns": ts,
        "gyro": gyro,
        "accel": accel,
        "temp_c": temp,
        "time_quality": quality,
    }


def load_p4_imu(path) -> dict:
    """Load the P4 IMU from the firmware binary or its converted CSV."""
    path = Path(path)
    if path.suffix == ".bin":
        return load_p4_raw(path)
    table = _read_csv_table(path, P4_IMU_COLUMNS)
    ts = np.atleast_1d(table["ts_ns"]).astype(np.int64)
    gyro = np.column_stack([table["gx_dps"], table["gy_dps"], table["gz_dps"]])
    accel = np.column_stack([table["ax_g"], table["ay_g"], table["az_g"]])
    temp = np.atleast_1d(table["temp_c"])
    ts, (gyro, accel, temp), quality = _sanitize(ts, gyro, accel, temp)
    return {
        "ts_ns": ts,
        "gyro": gyro,
        "accel": accel,
        "temp_c": temp,
        "time_quality": quality,
    }


def load_phone_imu(path: Path) -> dict:
    """Load ``phone/imu_raw.csv``, preserving the two sensor masks."""
    table = _read_csv_table(Path(path), PHONE_IMU_COLUMNS, allow_empty_fields=True)
    # The HAL can deliver buffered events slightly out of order; sort by the
    # monotonic event time so interpolation always sees increasing stamps.
    table = table[np.argsort(table["ts_mono_ns"], kind="stable")]
    gyro = np.column_stack([table["gx_dps"], table["gy_dps"], table["gz_dps"]])
    accel = np.column_stack([table["ax_g"], table["ay_g"], table["az_g"]])
    return {
        "ts_ntp_ns": np.atleast_1d(table["ts_ntp_ns"]).astype(np.int64),
        "ts_mono_ns": np.atleast_1d(table["ts_mono_ns"]).astype(np.int64),
        "ts_gps_ns": np.atleast_1d(table["ts_gps_ns"]).astype(np.int64),
        "gyro": gyro,
        "accel": accel,
        "gyro_mask": np.isfinite(gyro).all(axis=1),
        "accel_mask": np.isfinite(accel).all(axis=1),
    }


def load_fused(path: Path) -> tuple[np.ndarray, np.ndarray]:
    """Load ``vqf_fused.bin`` as (timestamps, scalar-first quaternions)."""
    records = _read_records(Path(path), FUSED_RECORD_DTYPE)
    ts = records["ts_ns"].astype(np.int64)
    quat = records["quat"].astype(np.float64)
    ts, (quat,), _ = _sanitize(ts, quat)
    return ts, quat


def load_vio_imu(path: Path) -> dict:
    """Load ``composer/vio_imu.csv`` (clock-mapped P4 stream).

    The layout matches the phone CSV so the C++ front-end can use one reader.
    ``ts_mono_ns`` keeps the original P4-domain stamp for provenance.
    """
    table = _read_csv_table(Path(path), PHONE_IMU_COLUMNS)
    gyro = np.column_stack([table["gx_dps"], table["gy_dps"], table["gz_dps"]])
    accel = np.column_stack([table["ax_g"], table["ay_g"], table["az_g"]])
    return {
        "ts_ntp_ns": np.atleast_1d(table["ts_ntp_ns"]).astype(np.int64),
        "ts_mono_ns": np.atleast_1d(table["ts_mono_ns"]).astype(np.int64),
        "gyro": gyro,
        "accel": accel,
        "gyro_mask": np.ones(gyro.shape[0], dtype=bool),
        "accel_mask": np.ones(accel.shape[0], dtype=bool),
    }


def load_gt(path: Path) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Load ``gt_orientation.csv`` as (timestamps, quaternions, positions)."""
    table = _read_csv_table(Path(path), GT_COLUMNS)
    quat = np.column_stack([table["qw"], table["qx"], table["qy"], table["qz"]])
    pos = np.column_stack([table["px"], table["py"], table["pz"]])
    return np.atleast_1d(table["ts_ns"]).astype(np.int64), quat, pos


def load_meta(path: Path) -> dict:
    """Read a ``meta.json`` and name the file when it is not valid JSON."""
    path = Path(path)
    raw = path.read_bytes()
    try:
        return json.loads(raw)
    except (json.JSONDecodeError, UnicodeDecodeError) as exc:
        head = raw[:16].hex(" ")
        raise ValueError(
            f"{path}: not a JSON meta ({type(exc).__name__}); first bytes "
            f"[{head}] - corrupt or overwritten file (re-pull the session)"
        ) from exc


def write_bin(
    path: Path,
    records: np.ndarray,
    *,
    magic: bytes,
    finalized: bool = True,
    stray_tail: bytes = b"",
    start_ns: int = 0,
    boundary_ns: int = 0,
    odr_hz: int = 0,
    time_base: int = 1,
    imu_name: str = "",
    clock_source: str = "",
    fw_version: str = "",
) -> Path:
    """Write one version-1 binary log (synthetic data and tests)."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    header = np.zeros(1, dtype=HEADER_DTYPE)
    header["magic"] = magic
    header["header_size"] = HEADER_BYTES
    header["record_size"] = records.dtype.itemsize
    header["format_version"] = FORMAT_VERSION
    header["start_ns"] = start_ns
    header["boundary_ns"] = boundary_ns
    header["odr_hz"] = odr_hz
    header["time_base"] = time_base
    header["imu_name"] = imu_name.encode()
    header["clock_source"] = clock_source.encode()
    header["fw_version"] = fw_version.encode()
    with path.open("wb") as handle:
        handle.write(header.tobytes())
        handle.write(np.ascontiguousarray(records).tobytes())
        if finalized:
            footer = np.zeros(1, dtype=FOOTER_DTYPE)
            footer["magic"] = FOOTER_MAGIC
            footer["record_count"] = records.size
            handle.write(footer.tobytes())
        handle.write(stray_tail)
    return path

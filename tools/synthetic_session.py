#!/usr/bin/env python3
"""Generate synthetic sessions and read the documented dataset formats.

The module is intentionally dependency-free: it uses only the Python standard
library so a fresh clone can create a valid session before any component is
built. It is both a command line tool and the reference parser used by the
format tests.

Usage:
    python tools/synthetic_session.py --out /tmp/example-session
"""

from __future__ import annotations

import argparse
import json
import math
import struct
from pathlib import Path
from typing import Iterable

HEADER_SIZE = 92
RAW_RECORD_SIZE = 44
FUSED_RECORD_SIZE = 32
FOOTER_SIZE = 16
FORMAT_VERSION = 1

RAW_MAGIC = b"P4RAW001"
FUSED_MAGIC = b"P4VQF001"
FOOTER_MAGIC = b"P4END001"

HEADER_STRUCT = struct.Struct("<8sIIHHqqIB3x16s16s16s")
RAW_RECORD_STRUCT = struct.Struct("<Iq3f3ffB3x")
FUSED_RECORD_STRUCT = struct.Struct("<Iq4fB3x")
FOOTER_STRUCT = struct.Struct("<8sQ")

PHONE_COLUMNS = (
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
GT_COLUMNS = ("ts_ns", "qw", "qx", "qy", "qz", "px", "py", "pz")

assert HEADER_STRUCT.size == HEADER_SIZE
assert RAW_RECORD_STRUCT.size == RAW_RECORD_SIZE
assert FUSED_RECORD_STRUCT.size == FUSED_RECORD_SIZE
assert FOOTER_STRUCT.size == FOOTER_SIZE


def _cstr(raw: bytes) -> str:
    return raw.split(b"\x00", 1)[0].decode("ascii", "replace")


def _fixed(text: str, size: int) -> bytes:
    encoded = text.encode("ascii", "replace")
    if len(encoded) > size:
        raise ValueError(f"{text!r} does not fit in {size} bytes")
    return encoded + b"\x00" * (size - len(encoded))


def pack_header(
    *,
    magic: bytes,
    record_size: int,
    start_ns: int = 0,
    boundary_ns: int = 0,
    odr_hz: int = 1600,
    time_base: int = 1,
    imu_name: str = "",
    clock_source: str = "",
    fw_version: str = "",
) -> bytes:
    return HEADER_STRUCT.pack(
        magic,
        HEADER_SIZE,
        record_size,
        FORMAT_VERSION,
        0,
        start_ns,
        boundary_ns,
        odr_hz,
        time_base,
        _fixed(imu_name, 16),
        _fixed(clock_source, 16),
        _fixed(fw_version, 16),
    )


def pack_raw_record(
    seq: int,
    ts_ns: int,
    gyro_dps: Iterable[float],
    accel_g: Iterable[float],
    temp_c: float = 25.0,
    flags: int = 0,
) -> bytes:
    gx, gy, gz = gyro_dps
    ax, ay, az = accel_g
    return RAW_RECORD_STRUCT.pack(seq, ts_ns, gx, gy, gz, ax, ay, az, temp_c, flags)


def pack_fused_record(
    seq: int, ts_ns: int, quat_wxyz: Iterable[float], flags: int = 0
) -> bytes:
    qw, qx, qy, qz = quat_wxyz
    return FUSED_RECORD_STRUCT.pack(seq, ts_ns, qw, qx, qy, qz, flags)


def write_binary(
    path: Path,
    *,
    magic: bytes,
    record_size: int,
    records: Iterable[bytes],
    finalized: bool = True,
    start_ns: int = 0,
    boundary_ns: int = 0,
    odr_hz: int = 1600,
    time_base: int = 1,
    imu_name: str = "",
    clock_source: str = "",
    fw_version: str = "",
) -> Path:
    """Write one complete version-1 binary log."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    payload = list(records)
    for rec in payload:
        if len(rec) != record_size:
            raise ValueError(f"record is {len(rec)} bytes, expected {record_size}")
    with path.open("wb") as f:
        f.write(
            pack_header(
                magic=magic,
                record_size=record_size,
                start_ns=start_ns,
                boundary_ns=boundary_ns,
                odr_hz=odr_hz,
                time_base=time_base,
                imu_name=imu_name,
                clock_source=clock_source,
                fw_version=fw_version,
            )
        )
        for rec in payload:
            f.write(rec)
        if finalized:
            f.write(FOOTER_STRUCT.pack(FOOTER_MAGIC, len(payload)))
    return path


def read_binary(path: Path) -> dict:
    """Parse a version-1 log and apply the documented crash rule.

    Returns a dictionary with ``header``, ``records``, ``footer``,
    ``finalized``, ``damaged_bytes`` and ``sequence_continuous``. Records are
    dictionaries with the fields of the relevant record type.
    """
    path = Path(path)
    data = path.read_bytes()
    if len(data) < HEADER_SIZE:
        raise ValueError(f"{path}: shorter than a file header")
    fields = HEADER_STRUCT.unpack_from(data, 0)
    header = {
        "magic": fields[0],
        "header_size": fields[1],
        "record_size": fields[2],
        "format_version": fields[3],
        "reserved0": fields[4],
        "start_ns": fields[5],
        "boundary_ns": fields[6],
        "odr_hz": fields[7],
        "time_base": fields[8],
        "imu_name": _cstr(fields[9]),
        "clock_source": _cstr(fields[10]),
        "fw_version": _cstr(fields[11]),
    }
    if header["magic"] == RAW_MAGIC:
        rec_size = RAW_RECORD_SIZE
        record_struct = RAW_RECORD_STRUCT
    elif header["magic"] == FUSED_MAGIC:
        rec_size = FUSED_RECORD_SIZE
        record_struct = FUSED_RECORD_STRUCT
    else:
        raise ValueError(f"{path}: unknown magic {header['magic']!r}")
    if header["header_size"] != HEADER_SIZE:
        raise ValueError(f"{path}: bad header size {header['header_size']}")
    if header["record_size"] != rec_size:
        raise ValueError(f"{path}: bad record size {header['record_size']}")
    if header["format_version"] != FORMAT_VERSION:
        raise ValueError(f"{path}: unsupported version {header['format_version']}")

    footer = None
    body_end = len(data)
    if len(data) >= HEADER_SIZE + FOOTER_SIZE:
        magic, count = FOOTER_STRUCT.unpack_from(data, len(data) - FOOTER_SIZE)
        if magic == FOOTER_MAGIC:
            footer = {"magic": magic, "record_count": count}
            body_end -= FOOTER_SIZE

    n_complete = max(0, (body_end - HEADER_SIZE) // rec_size)
    records = []
    continuous = True
    expected = None
    for index in range(n_complete):
        offset = HEADER_SIZE + index * rec_size
        values = record_struct.unpack_from(data, offset)
        seq = values[0]
        if expected is None:
            expected = seq
        if seq != expected:
            continuous = False
            break
        expected += 1
        if header["magic"] == RAW_MAGIC:
            records.append(
                {
                    "seq": seq,
                    "ts_ns": values[1],
                    "gyro_dps": list(values[2:5]),
                    "accel_g": list(values[5:8]),
                    "temp_c": values[8],
                    "flags": values[9],
                }
            )
        else:
            records.append(
                {
                    "seq": seq,
                    "ts_ns": values[1],
                    "quat": list(values[2:6]),
                    "flags": values[6],
                }
            )

    used = HEADER_SIZE + len(records) * rec_size
    keep_footer = footer is not None and footer["record_count"] == len(records)
    expected_end = used + (FOOTER_SIZE if keep_footer else 0)
    return {
        "header": header,
        "records": records,
        "footer": footer,
        "finalized": footer is not None,
        "sequence_continuous": continuous,
        "damaged_bytes": max(0, len(data) - expected_end),
    }


def _fmt_number(value: float) -> str:
    return f"{value:.9g}"


def format_phone_row(
    ts_ntp_ns: int,
    ts_mono_ns: int,
    ts_gps_ns: int,
    gyro_dps: Iterable[float] | None = None,
    accel_g: Iterable[float] | None = None,
) -> str:
    if (gyro_dps is None) == (accel_g is None):
        raise ValueError("exactly one of gyro_dps and accel_g must be present")
    gyro_cells = ["", "", ""]
    accel_cells = ["", "", ""]
    if gyro_dps is not None:
        gyro_cells = [_fmt_number(v) for v in gyro_dps]
    if accel_g is not None:
        accel_cells = [_fmt_number(v) for v in accel_g]
    cells = [str(ts_ntp_ns), str(ts_mono_ns), str(ts_gps_ns)]
    return ",".join(cells + gyro_cells + accel_cells) + "\n"


def write_phone_csv(path: Path, rows: Iterable[str]) -> Path:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as f:
        f.write(",".join(PHONE_COLUMNS) + "\n")
        for row in rows:
            f.write(row)
    return path


def read_phone_csv(path: Path) -> list[dict]:
    path = Path(path)
    lines = path.read_text(encoding="utf-8").splitlines()
    if not lines or tuple(lines[0].split(",")) != PHONE_COLUMNS:
        raise ValueError(f"{path}: unexpected header")
    rows = []
    for number, line in enumerate(lines[1:], start=2):
        cells = line.split(",")
        if len(cells) != len(PHONE_COLUMNS):
            raise ValueError(f"{path}:{number}: expected 9 columns")
        row = {}
        for name, cell in zip(PHONE_COLUMNS, cells):
            if cell == "":
                row[name] = None
            elif name.startswith("ts_"):
                row[name] = int(cell)
            else:
                row[name] = float(cell)
        rows.append(row)
    return rows


def write_gt_csv(path: Path, rows: Iterable[tuple]) -> Path:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as f:
        f.write(",".join(GT_COLUMNS) + "\n")
        for ts_ns, qw, qx, qy, qz, px, py, pz in rows:
            f.write(
                f"{ts_ns},{_fmt_number(qw)},{_fmt_number(qx)},"
                f"{_fmt_number(qy)},{_fmt_number(qz)},"
                f"{_fmt_number(px)},{_fmt_number(py)},{_fmt_number(pz)}\n"
            )
    return path


def _quat_z(angle_rad: float) -> tuple[float, float, float, float]:
    return (
        math.cos(angle_rad / 2.0),
        0.0,
        0.0,
        math.sin(angle_rad / 2.0),
    )


def generate_session(
    root: Path,
    *,
    duration_s: float = 4.0,
    odr_hz: int = 1600,
    phone_hz: int = 400,
    gt_hz: float = 20.0,
    start_ns: int = 1_700_000_000_000_000_000,
    imu_name: str = "ICM-45686",
    fw_version: str = "0.1.0",
) -> dict:
    """Create a complete synthetic session in the documented layout."""
    root = Path(root)
    phone_dir = root / "phone"
    p4_dir = root / "p4"
    composer_dir = root / "composer"
    for directory in (phone_dir, p4_dir, composer_dir):
        directory.mkdir(parents=True, exist_ok=True)

    raw_records = []
    fused_records = []
    n_samples = int(round(duration_s * odr_hz))
    period_ns = int(round(1e9 / odr_hz))
    for seq in range(n_samples):
        t_ns = start_ns + seq * period_ns
        t_s = (t_ns - start_ns) * 1e-9
        angle = 0.5 * t_s
        gyro = (2.0 * math.sin(2.0 * math.pi * 0.3 * t_s), 0.0, 30.0)
        accel = (
            0.15 * math.sin(2.0 * math.pi * 0.5 * t_s),
            -0.15 * math.cos(2.0 * math.pi * 0.5 * t_s),
            1.0,
        )
        raw_records.append(
            pack_raw_record(seq, t_ns, gyro, accel, temp_c=27.0 + 0.01 * seq % 0.5)
        )
        fused_records.append(pack_fused_record(seq, t_ns, _quat_z(angle)))

    write_binary(
        p4_dir / "imu_raw.bin",
        magic=RAW_MAGIC,
        record_size=RAW_RECORD_SIZE,
        records=raw_records,
        start_ns=start_ns,
        boundary_ns=start_ns,
        odr_hz=odr_hz,
        time_base=1,
        imu_name=imu_name,
        clock_source="clkkin-32k",
        fw_version=fw_version,
    )
    write_binary(
        p4_dir / "vqf_fused.bin",
        magic=FUSED_MAGIC,
        record_size=FUSED_RECORD_SIZE,
        records=fused_records,
        start_ns=start_ns,
        boundary_ns=start_ns,
        odr_hz=odr_hz,
        time_base=1,
        imu_name=imu_name,
        clock_source="clkkin-32k",
        fw_version=fw_version,
    )

    phone_period_ns = int(round(1e9 / phone_hz))
    phone_rows = []
    n_phone = int(round(duration_s * phone_hz))
    for index in range(n_phone):
        t_ns = start_ns + index * phone_period_ns
        t_s = (t_ns - start_ns) * 1e-9
        gps_ns = start_ns - 2_000_000_000
        gyro = (2.0 * math.sin(2.0 * math.pi * 0.3 * t_s), 0.0, 30.0)
        accel = (
            0.15 * math.sin(2.0 * math.pi * 0.5 * t_s),
            -0.15 * math.cos(2.0 * math.pi * 0.5 * t_s),
            1.0,
        )
        phone_rows.append(
            format_phone_row(t_ns, t_ns, gps_ns, gyro_dps=gyro)
        )
        phone_rows.append(
            format_phone_row(t_ns + 250_000, t_ns + 250_000, gps_ns, accel_g=accel)
        )
    write_phone_csv(phone_dir / "imu_raw.csv", phone_rows)

    phone_meta = {
        "format": "phone-session-v0",
        "device": "phone",
        "handshake_ok": True,
        "ntp_ok": True,
        "camera_config": "1280x720@240",
        "stabilization": "off",
        "preview": "on",
        "s_attempts": 1,
        "s_emit_utc_ns": start_ns - 3_000_000_000,
        "s_emit_mono_ns": start_ns - 3_000_000_000,
        "s_ack_recv_utc_ns": start_ns - 2_900_000_000,
        "s_ack_recv_mono_ns": start_ns - 2_900_000_000,
        "start_boundary_utc_ns": start_ns,
        "start_boundary_mono_ns": start_ns,
        "start_boundary_lateness_ms": 1,
        "e_attempts": 1,
        "e_emit_utc_ns": start_ns + int(duration_s * 1e9),
        "e_emit_mono_ns": start_ns + int(duration_s * 1e9),
        "e_ack_recv_utc_ns": start_ns + int(duration_s * 1e9) + 50_000_000,
        "e_ack_recv_mono_ns": start_ns + int(duration_s * 1e9) + 50_000_000,
        "video_start_utc_ns": start_ns,
        "video_start_mono_ns": start_ns,
        "video_end_utc_ns": start_ns + int(duration_s * 1e9),
        "imu_start_utc_ns": start_ns,
        "imu_start_mono_ns": start_ns,
        "imu_end_utc_ns": start_ns + int(duration_s * 1e9),
        "imu_gyro_rows": n_phone,
        "imu_accel_rows": n_phone,
        "imu_io_errors": 0,
        "ntp_offset_ms": 0,
        "ntp_rtt_ms": 12,
        "s_ack_attempt": 1,
        "e_ack_attempt": 1,
        "abort_reason": None,
        "morse_rx": {
            "blocks": 100,
            "blocks_muted": 2,
            "elements": 40,
            "letters": 10,
            "messages": 2,
            "edges": 80,
            "peak_amp": 1200,
            "abort_votes": 0,
            "abort_noise": 0,
            "abort_symbols": 0,
            "abort_letter": 0,
            "abort_unconfirmed": 0,
            "abort_mismatch": 0,
        },
        "audio_effects": "none",
    }
    (phone_dir / "meta.json").write_text(
        json.dumps(phone_meta, indent=2) + "\n", encoding="utf-8"
    )

    p4_meta = {
        "format": f"imu_raw.bin-v{FORMAT_VERSION}",
        "fused_format": f"vqf_fused.bin-v{FORMAT_VERSION}",
        "fw_version": fw_version,
        "imu": imu_name,
        "clock_source": "clkkin-32k",
        "sd": {
            "slot": 0,
            "bus": "iomux",
            "width": 4,
            "freq_khz": 4000,
            "mount_attempt": 1,
            "card": "SYNTH",
            "serial": 1,
            "capacity_bytes": 32_000_000_000,
        },
        "calibration": {
            "status": "boot",
            "applied": True,
            "accel_bias_g": [0.0, 0.0, 0.0],
            "gyro_bias_dps": [0.0, 0.0, 0.0],
        },
        "odr_hz": odr_hz,
        "measured_rate_hz": float(odr_hz),
        "rate_source": "nominal CLKIN period",
        "sample_period_ns": period_ns,
        "measured_period_ns": period_ns,
        "grid_span_ns": (n_samples - 1) * period_ns,
        "time_base": "utc",
        "ntp": {
            "state": "synced",
            "detail": "synthetic",
            "enabled": True,
            "wifi_connected": True,
            "synced": True,
            "utc_valid": True,
            "ssid": "",
            "ip": "",
            "server": "pool.ntp.org",
            "offset_ns": 0,
            "rtt_ns": 12_000_000,
            "samples": 3,
            "attempts": 3,
            "failures": 0,
            "last_sync_utc_ns": start_ns - 5_000_000_000,
        },
        "start_boundary_ns": start_ns,
        "s_onset_ns": start_ns - 500_000_000,
        "s_ack_emit_ns": start_ns - 400_000_000,
        "e_onset_ns": start_ns + int(duration_s * 1e9),
        "e_ack_emit_ns": start_ns + int(duration_s * 1e9) + 50_000_000,
        "raw_records": n_samples,
        "fused_records": n_samples,
        "queue_dropped": 0,
        "fifo_overflows": 0,
        "grid_backward_clamped": 0,
        "write_failed": False,
        "write_errors": 0,
        "max_sync_ms": 12.5,
        "morse_rx": {
            "blocks": 100,
            "blocks_muted": 2,
            "elements": 40,
            "letters": 10,
            "messages": 2,
            "edges": 80,
            "peak_amp": 1200,
            "abort": {
                "votes": 0,
                "noise": 0,
                "symbols": 0,
                "letter": 0,
                "unconfirmed": 0,
                "mismatch": 0,
            },
        },
        "finalized": True,
    }
    (p4_dir / "meta.json").write_text(
        json.dumps(p4_meta, indent=2) + "\n", encoding="utf-8"
    )

    gt_rows = []
    n_gt = int(round(duration_s * gt_hz))
    for index in range(n_gt):
        t_ns = start_ns + int(round(index * 1e9 / gt_hz))
        t_s = (t_ns - start_ns) * 1e-9
        qw, qx, qy, qz = _quat_z(0.5 * t_s)
        gt_rows.append((t_ns, qw, qx, qy, qz, 0.0, 0.0, 0.0))
    write_gt_csv(composer_dir / "gt_orientation.csv", gt_rows)

    return {
        "root": root,
        "phone_dir": phone_dir,
        "p4_dir": p4_dir,
        "composer_dir": composer_dir,
        "phone_csv": phone_dir / "imu_raw.csv",
        "phone_meta": phone_dir / "meta.json",
        "p4_raw": p4_dir / "imu_raw.bin",
        "p4_fused": p4_dir / "vqf_fused.bin",
        "p4_meta": p4_dir / "meta.json",
        "gt_csv": composer_dir / "gt_orientation.csv",
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, help="session directory to create")
    parser.add_argument("--duration", type=float, default=4.0, help="seconds")
    parser.add_argument("--odr", type=int, default=1600, help="P4 output rate")
    parser.add_argument("--phone-rate", type=int, default=400, help="phone row rate")
    parser.add_argument("--name", default="synthetic_session", help="directory name")
    args = parser.parse_args(argv)
    target = Path(args.out) / args.name
    paths = generate_session(
        target,
        duration_s=args.duration,
        odr_hz=args.odr,
        phone_hz=args.phone_rate,
    )
    print(paths["root"])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

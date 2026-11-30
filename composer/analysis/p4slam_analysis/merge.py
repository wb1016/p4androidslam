"""Assemble the documented session layout from the two device directories.

The devices write independently, for example:

    sessions/phone/<phone-session>/phone/{video_*.mp4,imu_raw.csv,meta.json}
    sessions/recorder/<recorder-session>/{imu_raw.bin,vqf_fused.bin,...}

``merge`` produces:

    sessions/{date}_{run}_{imu}/
        phone/  video_*.mp4, imu_raw.csv, meta.json
        p4/     imu_raw.bin, vqf_fused.bin, meta.json
        merge.json

Files are hardlinked by default, with symlink and copy fallbacks recorded per
file. The composer only writes under ``composer/``, so a hardlink is safe; a
damaged P4 log should still be repaired after it is off the device, because a
repair truncates the hardlinked source too.

Pairing is owned by the pairing tool, not re-derived here. A recorded
``correlation`` below ``RIGID_CORR_MIN`` marks the pair as desk-side: the two
devices were not rigidly mounted together, so no constant camera-IMU transform
exists and the session cannot produce a ground truth.
"""

from __future__ import annotations

import json
import os
import shutil
import time
from pathlib import Path

from . import session

MANIFEST_NAME = "merge.json"
MANIFEST_FORMAT = "p4slam-merged-session-v1"

RIGID_CORR_MIN = 0.83
LINK_MODES = ("hardlink", "symlink", "copy")

_PHONE_FILES = ("imu_raw.csv", "meta.json")
_P4_FILES = ("imu_raw.bin", "imu_raw.csv", "vqf_fused.bin", "meta.json")


def _device_dir(path, inner: str) -> Path:
    """Accept either the session directory or its device subdirectory."""
    path = Path(path)
    if (path / inner / "meta.json").exists():
        return path / inner
    return path


def _name_hints(phone_dir: Path, p4_dir: Path) -> list[str]:
    names: list[str] = []
    for path in (phone_dir, phone_dir.parent, p4_dir, p4_dir.parent):
        if path.name and path.name not in names:
            names.append(path.name)
    return names


def _token(names: list[str], prefix: str, *, digits: bool = False):
    for name in names:
        for part in name.split("_"):
            if digits:
                if len(part) == 8 and part.isdigit():
                    return part
            elif part.startswith(prefix) and part[len(prefix) :].isdigit():
                return part
    return None


def _chip(names: list[str]) -> str | None:
    for name in names:
        parts = name.split("_")
        for index, part in enumerate(parts):
            if part.startswith("run") and part[3:].isdigit() and index + 1 < len(parts):
                return parts[index + 1]
    return None


def session_name(
    phone_dir, p4_dir, p4_meta: dict | None = None, name: str | None = None
) -> str:
    """Derive ``{date}_{run}_{imu}`` from the device directory names.

    The phone directory normally carries the date and run id. A recorder that
    never obtained UTC has an ``undated`` prefix, so the chip name comes from
    ``p4/meta.json`` first and the directory name second. An explicit name
    always wins.
    """
    if name:
        return name
    names = _name_hints(Path(phone_dir), Path(p4_dir))
    date = _token(names, "", digits=True) or "undated"
    run = _token(names, "run") or "rununknown"
    imu = (p4_meta or {}).get("imu") or _chip(names) or "unknown"
    imu = str(imu).strip().replace(" ", "-")
    return f"{date}_{run}_{imu}"


def _link(source: Path, destination: Path, mode: str) -> str:
    """Place one file and return the mechanism that worked."""
    destination.parent.mkdir(parents=True, exist_ok=True)
    if mode == "hardlink":
        try:
            os.link(source, destination)
            return "hardlink"
        except OSError:
            pass
    if mode in ("hardlink", "symlink"):
        try:
            os.symlink(
                os.path.relpath(source.resolve(), destination.parent), destination
            )
            return "symlink"
        except OSError:
            pass
    shutil.copy2(source, destination)
    return "copy"


def merge(
    phone_source,
    p4_source,
    *,
    out_root,
    name: str | None = None,
    mode: str = "hardlink",
    force: bool = False,
    correlation: float | None = None,
    require_video: bool = True,
) -> dict:
    """Build the merged session and return its manifest.

    Raises FileNotFoundError for missing device files, FileExistsError for an
    existing directory this tool did not create (or one being replaced without
    ``force``), and ValueError for an unknown link mode.
    """
    if mode not in LINK_MODES:
        raise ValueError(f"mode must be one of {LINK_MODES} (got {mode!r})")
    phone_dir = _device_dir(phone_source, "phone")
    p4_dir = _device_dir(p4_source, "p4")

    missing = [
        str(phone_dir / name)
        for name in _PHONE_FILES
        if not (phone_dir / name).exists()
    ]
    missing += [
        str(p4_dir / name)
        for name in ("vqf_fused.bin", "meta.json")
        if not (p4_dir / name).exists()
    ]
    if not (p4_dir / "imu_raw.bin").exists() and not (p4_dir / "imu_raw.csv").exists():
        missing.append(str(p4_dir / "imu_raw.bin"))
    if missing:
        raise FileNotFoundError("missing device file(s): " + ", ".join(missing))

    video = next(iter(sorted(phone_dir.glob("video_*.mp4"))), None)
    if video is None and require_video:
        raise FileNotFoundError(
            f"no video_*.mp4 in {phone_dir} (a session without video has no "
            "camera-IMU transform and cannot produce GT; pass "
            "require_video=False to merge it as raw material)"
        )

    phone_meta = session.load_meta(phone_dir / "meta.json")
    p4_meta = session.load_meta(p4_dir / "meta.json")
    name = session_name(phone_dir, p4_dir, p4_meta, name)
    root = Path(out_root).expanduser() / name

    if root.exists():
        if not (root / MANIFEST_NAME).exists():
            raise FileExistsError(
                f"{root} exists and has no {MANIFEST_NAME} - refusing to "
                "replace a directory this tool did not create"
            )
        if not force:
            raise FileExistsError(
                f"{root} already exists (pass force=True to replace a previous merge)"
            )
        shutil.rmtree(root)

    files: list[dict] = []

    def place(source: Path, relative: str) -> None:
        used = _link(source, root / relative, mode)
        files.append(
            {
                "path": relative,
                "source": str(source.resolve()),
                "bytes": source.stat().st_size,
                "link": used,
            }
        )

    for filename in _PHONE_FILES:
        place(phone_dir / filename, f"phone/{filename}")
    if video is not None:
        place(video, f"phone/{video.name}")
    for filename in _P4_FILES:
        if (p4_dir / filename).exists():
            place(p4_dir / filename, f"p4/{filename}")

    warnings: list[str] = []
    if phone_meta.get("handshake_ok") is False:
        warnings.append("phone meta.json says handshake_ok=false")
    rigid = None
    if correlation is not None:
        correlation = float(correlation)
        rigid = correlation >= RIGID_CORR_MIN
        if not rigid:
            warnings.append(
                f"|gyro| correlation {correlation:.3f} < {RIGID_CORR_MIN}: "
                "desk-side pair - the camera-IMU transform is not constant, "
                "do not use for GT"
            )

    manifest = {
        "format": MANIFEST_FORMAT,
        "name": name,
        "created_utc_ns": time.time_ns(),
        "phone_source": str(Path(phone_source).resolve()),
        "p4_source": str(Path(p4_source).resolve()),
        "phone_dir": str(phone_dir.resolve()),
        "p4_dir": str(p4_dir.resolve()),
        "imu": p4_meta.get("imu"),
        "clock_source": p4_meta.get("clock_source"),
        "fw_version": p4_meta.get("fw_version"),
        "video": video.name if video is not None else None,
        "mode": mode,
        "correlation": correlation,
        "rigid": rigid,
        "warnings": [warning for warning in warnings if warning],
        "files": files,
    }
    (root / MANIFEST_NAME).write_text(json.dumps(manifest, indent=2))
    return manifest

#!/usr/bin/env python3
"""Re-encode session videos that exceed an archive bitrate budget.

The phone records near 50 Mbit/s so that the visual estimator sees clean
frames. Long-term storage does not need that bitrate. This tool scans MP4
files, probes the video stream, and re-encodes only the files above a
threshold with a fixed libx264 recipe.

Safety rules:

* the encode is written to a hidden temporary file in the destination
  directory and only replaces the source when ffmpeg succeeds and the result
  is smaller;
* a hidden JSON marker next to the result records the source identity, the
  recipe, and the output bitrate, so a later run does not apply a second
  lossy pass;
* a marker that no longer matches the file (size or modification time) is
  ignored;
* ``--keep-original`` writes ``<stem>.crf20.mp4`` and leaves the source
  untouched;
* ``--dry-run`` reports candidates without running ffmpeg.

Timing caveat: the archive recipe forces ``fps=240``. The phone captures at
approximately 240.06 fps, so the encode respaces frames onto an exact 240 Hz
grid. Run the visual estimator before archiving whenever the original frame
timestamps matter. The marker records the retiming so a later reader can see
that the file is not the camera-original.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path

ARCHIVE_FPS = 240
ARCHIVE_CRF = 20
ARCHIVE_PRESET = "fast"
DEFAULT_LIMIT_MBPS = 35.0
TEMP_TAG = ".transcode-tmp.mp4"
MARKER_TAG = ".compressed.json"
MARKER_TOOL = "compress_session_videos"
_ARCHIVED_NAME = re.compile(r"\.crf\d+\.mp4$", re.IGNORECASE)


def _as_int(value):
    try:
        return int(value)
    except (TypeError, ValueError):
        return None


def _as_float(value):
    try:
        return float(value)
    except (TypeError, ValueError):
        return None


def human_bitrate(bits_per_second: int | None) -> str:
    if not bits_per_second:
        return "unknown bitrate"
    return f"{bits_per_second / 1e6:.1f} Mbps"


def human_bytes(count: int) -> str:
    value = float(count)
    for unit in ("B", "KiB", "MiB", "GiB", "TiB"):
        if value < 1024 or unit == "TiB":
            return f"{value:.1f} {unit}"
        value /= 1024
    raise AssertionError("unreachable")


def human_duration(seconds: float | None) -> str:
    if seconds is None:
        return "unknown duration"
    return f"{seconds / 60:.1f} min"


def probe_video(path: Path) -> dict:
    """Return the first video stream's geometry and bitrate."""
    command = [
        "ffprobe",
        "-v",
        "error",
        "-select_streams",
        "v:0",
        "-show_entries",
        "stream=codec_name,width,height,avg_frame_rate,bit_rate:"
        "format=bit_rate,duration,size",
        "-of",
        "json",
        str(path),
    ]
    completed = subprocess.run(command, capture_output=True, text=True)
    if completed.returncode != 0:
        detail = completed.stderr.strip() or f"ffprobe exited {completed.returncode}"
        raise RuntimeError(detail)
    document = json.loads(completed.stdout or "{}")
    streams = document.get("streams") or []
    if not streams:
        raise RuntimeError("no video stream")
    stream = streams[0]
    container = document.get("format") or {}

    size = _as_int(container.get("size"))
    if size is None:
        size = path.stat().st_size
    duration = _as_float(container.get("duration"))
    bitrate = _as_int(stream.get("bit_rate"))
    if bitrate is None:
        bitrate = _as_int(container.get("bit_rate"))
    if bitrate is None and duration and size:
        bitrate = int(size * 8 / duration)
    if bitrate is None:
        raise RuntimeError("bitrate is not reported and cannot be derived")

    return {
        "bitrate": bitrate,
        "size": size,
        "duration": duration,
        "codec": stream.get("codec_name"),
        "width": _as_int(stream.get("width")),
        "height": _as_int(stream.get("height")),
        "frame_rate": stream.get("avg_frame_rate"),
    }


def marker_path(path: Path) -> Path:
    return path.with_name(f".{path.name}{MARKER_TAG}")


def archived_name(path: Path) -> Path:
    return path.with_name(f"{path.stem}.crf{ARCHIVE_CRF}.mp4")


def _matches_marker(data: dict, path: Path, fields: tuple[str, str]) -> bool:
    try:
        stat = path.stat()
    except OSError:
        return False
    return data.get(fields[0]) == stat.st_size and data.get(fields[1]) == stat.st_mtime_ns


def read_output_marker(path: Path) -> dict | None:
    """Read the marker that describes *path* itself, if it is still valid."""
    try:
        data = json.loads(marker_path(path).read_text())
    except (OSError, ValueError):
        return None
    if data.get("tool") != MARKER_TOOL:
        return None
    if not _matches_marker(data, path, ("output_size", "output_mtime_ns")):
        return None
    return data


def read_copy_marker(source: Path, output: Path) -> dict | None:
    """Read a keep-original marker that still describes *source* and *output*."""
    data = read_output_marker(output)
    if data is None:
        return None
    try:
        source_stat = source.stat()
    except OSError:
        return None
    if data.get("source_size") != source_stat.st_size:
        return None
    if data.get("source_mtime_ns") != source_stat.st_mtime_ns:
        return None
    return data


def write_marker(path: Path, info: dict) -> None:
    stat = path.stat()
    document = {
        "tool": MARKER_TOOL,
        "recipe": {
            "codec": "libx264",
            "crf": ARCHIVE_CRF,
            "preset": ARCHIVE_PRESET,
            "fps": ARCHIVE_FPS,
        },
        "source_name": info["source_name"],
        "source_size": info["source_size"],
        "source_mtime_ns": info["source_mtime_ns"],
        "source_bitrate_bps": info["source_bitrate_bps"],
        "output_size": stat.st_size,
        "output_mtime_ns": stat.st_mtime_ns,
        "output_bitrate_bps": info["output_bitrate_bps"],
        "written_utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "retimed": True,
    }
    target = marker_path(path)
    temporary = target.with_name(target.name + ".tmp")
    temporary.write_text(json.dumps(document, indent=2) + "\n")
    os.replace(temporary, target)


def transcode(source: Path, destination: Path) -> Path:
    """Encode *source* into a hidden temporary file next to *destination*."""
    temporary = destination.with_name(f".{destination.name}{TEMP_TAG}")
    temporary.unlink(missing_ok=True)
    command = [
        "ffmpeg",
        "-hide_banner",
        "-nostdin",
        "-y",
        "-i",
        str(source),
        "-vf",
        f"fps={ARCHIVE_FPS}",
        "-c:v",
        "libx264",
        "-crf",
        str(ARCHIVE_CRF),
        "-preset",
        ARCHIVE_PRESET,
        str(temporary),
    ]
    print("  $ " + " ".join(command), flush=True)
    try:
        completed = subprocess.run(command)
    except BaseException:
        temporary.unlink(missing_ok=True)
        raise
    if completed.returncode != 0:
        temporary.unlink(missing_ok=True)
        raise RuntimeError(f"ffmpeg exited {completed.returncode}")
    if not temporary.exists() or temporary.stat().st_size == 0:
        temporary.unlink(missing_ok=True)
        raise RuntimeError("ffmpeg produced no output")
    return temporary


def find_videos(roots: list[Path]) -> list[Path]:
    found: list[Path] = []
    for root in roots:
        if root.is_file():
            if root.suffix.lower() != ".mp4":
                print(f"warning: {root} is not an MP4 file", file=sys.stderr)
                continue
            found.append(root)
        elif root.is_dir():
            found.extend(root.rglob("*.mp4"))
        else:
            print(f"warning: {root} does not exist", file=sys.stderr)
    return sorted(
        path
        for path in set(found)
        if path.is_file()
        and not path.name.endswith(TEMP_TAG)
        and not _ARCHIVED_NAME.search(path.name)
    )


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="re-encode session MP4s above a bitrate threshold"
    )
    parser.add_argument(
        "roots",
        nargs="*",
        type=Path,
        help="MP4 files or directories to scan (default: ./sessions)",
    )
    parser.add_argument(
        "--min-mbps",
        type=float,
        default=DEFAULT_LIMIT_MBPS,
        help=f"only process videos above this bitrate (default: {DEFAULT_LIMIT_MBPS:g})",
    )
    parser.add_argument(
        "--keep-original",
        action="store_true",
        help=f"write <stem>.crf{ARCHIVE_CRF}.mp4 and leave the source untouched",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="list candidates without running ffmpeg",
    )
    return parser


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    if shutil.which("ffmpeg") is None or shutil.which("ffprobe") is None:
        print("error: ffmpeg and ffprobe must be on PATH", file=sys.stderr)
        return 2

    roots = args.roots or [Path("sessions")]
    if not any(root.exists() for root in roots):
        print(
            "error: no input found; pass a session directory or MP4 file",
            file=sys.stderr,
        )
        return 2

    threshold = int(args.min_mbps * 1_000_000)
    videos = find_videos(roots)
    candidates = compressed = skipped = failed = unreadable = 0

    print(
        "mode: "
        + (
            f"keeping originals (outputs: <stem>.crf{ARCHIVE_CRF}.mp4)"
            if args.keep_original
            else "replacing originals in place"
        )
    )
    print(f"scanning {len(videos)} MP4 file(s) for >{args.min_mbps:g} Mbps")

    for source in videos:
        if source.stat().st_size == 0:
            print(f"skip {source}: empty file")
            skipped += 1
            continue

        marker = read_output_marker(source)
        if marker is not None:
            print(
                f"skip {source}: already archived at CRF "
                f"{marker.get('recipe', {}).get('crf')} "
                f"({human_bitrate(marker.get('output_bitrate_bps'))})"
            )
            skipped += 1
            continue

        destination = archived_name(source) if args.keep_original else source
        if args.keep_original:
            prior = read_copy_marker(source, destination)
            if prior is not None:
                print(f"skip {source}: archived copy exists: {destination}")
                skipped += 1
                continue

        try:
            info = probe_video(source)
        except Exception as exc:  # noqa: BLE001 - report and continue the batch
            print(f"skip {source}: unreadable ({exc})", file=sys.stderr)
            unreadable += 1
            continue

        if info["bitrate"] <= threshold:
            print(
                f"skip {source}: {human_bitrate(info['bitrate'])} "
                f"<= {args.min_mbps:g} Mbps"
            )
            skipped += 1
            continue

        candidates += 1
        print(f"\n{source}")
        print(
            f"  {human_bitrate(info['bitrate'])}, {human_bytes(info['size'])}, "
            f"{human_duration(info['duration'])}, "
            f"{info['width']}x{info['height']}"
        )
        if args.keep_original:
            print(f"  output: {destination}")

        if args.dry_run:
            where = f"to {destination}" if args.keep_original else "in place"
            print(
                f"  would transcode {where} with CRF {ARCHIVE_CRF}, "
                f"preset {ARCHIVE_PRESET}, {ARCHIVE_FPS} fps"
            )
            continue

        free = shutil.disk_usage(source.parent).free
        if free < info["size"]:
            print(
                f"  skip: only {human_bytes(free)} free; the temporary encode "
                f"needs about {human_bytes(info['size'])}",
                file=sys.stderr,
            )
            failed += 1
            continue

        source_mtime_ns = source.stat().st_mtime_ns
        temporary = None
        try:
            temporary = transcode(source, destination)
            result = probe_video(temporary)
        except Exception as exc:  # noqa: BLE001 - report and continue the batch
            if temporary is not None:
                temporary.unlink(missing_ok=True)
            print(f"  FAILED: {exc}", file=sys.stderr)
            failed += 1
            continue

        if result["size"] >= info["size"]:
            temporary.unlink(missing_ok=True)
            print(
                f"  kept original: re-encode is {human_bytes(result['size'])}, "
                f"not smaller than {human_bytes(info['size'])}"
            )
            skipped += 1
            continue

        try:
            os.replace(temporary, destination)
        except OSError as exc:
            temporary.unlink(missing_ok=True)
            print(f"  FAILED: cannot write output ({exc})", file=sys.stderr)
            failed += 1
            continue

        try:
            write_marker(
                destination,
                {
                    "source_name": source.name,
                    "source_size": info["size"],
                    "source_mtime_ns": source_mtime_ns,
                    "source_bitrate_bps": info["bitrate"],
                    "output_bitrate_bps": result["bitrate"],
                },
            )
        except OSError as exc:
            print(
                f"  warning: encoded, but the marker could not be written ({exc})",
                file=sys.stderr,
            )

        compressed += 1
        if args.keep_original:
            print(f"  wrote {destination} (source untouched)")
        print(
            f"  done: {human_bitrate(info['bitrate'])} -> "
            f"{human_bitrate(result['bitrate'])}, "
            f"{human_bytes(info['size'])} -> {human_bytes(result['size'])} "
            f"(saved {human_bytes(info['size'] - result['size'])})"
        )
        if result["bitrate"] > threshold:
            print(
                f"  note: still above {args.min_mbps:g} Mbps; the marker "
                "prevents a second lossy pass"
            )

    verb = "would compress" if args.dry_run else "compressed"
    print(
        f"\nsummary: {verb} "
        f"{candidates if args.dry_run else compressed}, "
        f"skipped {skipped}, failed {failed}"
        + (f", unreadable {unreadable}" if unreadable else "")
    )
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())

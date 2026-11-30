"""Video integrity and scene-texture scan.

An encoder can produce a container with the correct frame rate while most
frame buffers were never filled with image data. The resulting file looks
healthy to a container probe, so the only reliable detector is a decode of
every frame.

``scan`` streams the video through ffmpeg at a small fixed size and classifies
each frame as green, black, frozen, or normal. It also records a Laplacian
standard deviation as a cheap texture metric: a feature-poor scene is useless
to a monocular tracker even when the video is not corrupt.

These are screening tools, not a feature detector. Catastrophic corruption and
large blank surfaces are caught here; marginal texture is judged from the VIO
log after a run.
"""

from __future__ import annotations

import subprocess

import numpy as np

W, H = 64, 36
FRAME_BYTES = W * H * 3

GREEN_FRACTION_MAX = 0.01
BLACK_FRACTION_MAX = 0.01

FEATURELESS_LAP_STD = 0.02
FEATURELESS_FRACTION_MAX = 0.10
FEATURELESS_RUN_MAX_S = 2.0


def _longest_run(indices) -> int:
    longest = current = 0
    previous = None
    for index in indices:
        current = current + 1 if previous is not None and index == previous + 1 else 1
        longest = max(longest, current)
        previous = index
    return longest


def scan(path, *, width: int = W, height: int = H) -> dict:
    """Decode and classify every frame.

    Returns frame indices for green, black and frozen frames, plus one texture
    value per frame. Raises RuntimeError when nothing could be decoded.
    """
    frame_bytes = width * height * 3
    command = [
        "ffmpeg",
        "-v",
        "error",
        "-i",
        str(path),
        "-vf",
        f"scale={width}:{height}:flags=area",
        "-pix_fmt",
        "rgb24",
        "-f",
        "rawvideo",
        "-",
    ]
    process = subprocess.Popen(command, stdout=subprocess.PIPE, bufsize=frame_bytes * 8)
    frame_index = 0
    green: list[int] = []
    black: list[int] = []
    frozen: list[int] = []
    texture: list[float] = []
    previous = None
    try:
        while True:
            buf = process.stdout.read(frame_bytes)
            if len(buf) < frame_bytes:
                break
            frame = np.frombuffer(buf, dtype=np.uint8).reshape(height, width, 3)
            frame = frame.astype(np.int16)
            red, green_channel, blue = frame[..., 0], frame[..., 1], frame[..., 2]
            if (green_channel - (red + blue) // 2 > 20).mean() > 0.90:
                green.append(frame_index)
            elif frame.max() < 16:
                black.append(frame_index)
            raw = bytes(buf)
            if previous is not None and raw == previous:
                frozen.append(frame_index)
            previous = raw
            gray = (red.astype(np.float32) + green_channel + blue) / (3.0 * 255.0)
            laplacian = (
                -4.0 * gray[1:-1, 1:-1]
                + gray[:-2, 1:-1]
                + gray[2:, 1:-1]
                + gray[1:-1, :-2]
                + gray[1:-1, 2:]
            )
            texture.append(float(laplacian.std()))
            frame_index += 1
    finally:
        process.stdout.close()
        process.wait()
    if frame_index == 0:
        raise RuntimeError(
            f"no frames decoded from {path} (ffmpeg exit {process.returncode})"
        )
    return {
        "n": frame_index,
        "green": green,
        "black": black,
        "frozen": frozen,
        "texture": texture,
    }


def run_info(indices: list[int]) -> str:
    """One-line description of a frame-index list for the CLI."""
    if not indices:
        return "-"
    return (
        f"count={len(indices)} first={indices[0]} last={indices[-1]} "
        f"longest_run={_longest_run(indices)}"
    )


def summarize(result: dict, *, fps: float = 240.0) -> dict:
    """Turn a scan result into the JSON summary used by QA and acceptance.

    ``ok`` is the encoder-corruption verdict; ``feature_ok`` is the separate
    scene-texture verdict. Texture is binned into per-second coverage using the
    nominal frame rate.
    """
    n = int(result.get("n", 0) or 0)
    out: dict = {"frames": n}
    for key in ("green", "black", "frozen"):
        count = len(result.get(key, ()))
        out[key] = count
        out[f"{key}_fraction"] = round(count / n, 6) if n else 0.0
    bad = list(result.get("green", ())) + list(result.get("black", ()))
    out["first_bad_frame"] = min(bad) if bad else None
    out["ok"] = bool(
        n > 0
        and out["green_fraction"] <= GREEN_FRACTION_MAX
        and out["black_fraction"] <= BLACK_FRACTION_MAX
    )

    texture = np.asarray(result.get("texture", ()), dtype=np.float64)
    if n and texture.size == n:
        poor = np.flatnonzero(texture < FEATURELESS_LAP_STD)
        longest_s = _longest_run(poor) / fps if fps > 0 else 0.0
        out["featureless"] = int(poor.size)
        out["featureless_fraction"] = round(float(poor.size) / n, 6)
        out["featureless_longest_run_s"] = round(float(longest_s), 3)
        out["texture_p10"] = round(float(np.percentile(texture, 10)), 4)
        out["feature_ok"] = bool(
            out["featureless_fraction"] <= FEATURELESS_FRACTION_MAX
            and out["featureless_longest_run_s"] <= FEATURELESS_RUN_MAX_S
        )
    return out


def scan_summary(path, *, width: int = W, height: int = H, fps: float = 240.0) -> dict:
    return summarize(scan(path, width=width, height=height), fps=fps)

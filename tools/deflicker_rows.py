#!/usr/bin/env python3
"""Suppress per-row mains flicker in rolling-shutter video.

A rolling shutter exposes different rows at different instants. Under a
flickering light, consecutive frames therefore differ not only in overall
exposure but also in brightness down the image. A global deflicker filter can
flatten the frame average while leaving bands at the top and bottom untouched.

This tool pairs adjacent frames and matches their per-row mean and contrast:

    target_mean = (mean_a + mean_b) / 2
    target_std  = (std_a  + std_b)  / 2
    output      = (value - mean) * (target_std / std) + target_mean

Each frame appears in exactly one pair, so there is no temporal blending,
ghosting, or frame-rate reduction. Chroma planes receive the same per-row gain
around the neutral value, which preserves hue and saturation.

The pipeline is:

    ffmpeg -> raw yuv420p frames -> row normalisation -> ffmpeg (libx264)

The output bitrate is controlled with ``--crf``. ``--fps`` optionally resamples
after normalisation; without it the frames are passed through at the nominal
240 fps expected by the recorder.
"""

from __future__ import annotations

import argparse
import shutil
import subprocess
import sys

import numpy as np

NOMINAL_INPUT_FPS = 240
DEFAULT_CRF = 16
DEFAULT_PRESET = "medium"
CHUNK_FRAMES = 120


def probe_size(path: str) -> tuple[int, int]:
    completed = subprocess.run(
        [
            "ffprobe",
            "-v",
            "error",
            "-select_streams",
            "v:0",
            "-show_entries",
            "stream=width,height",
            "-of",
            "csv=p=0",
            path,
        ],
        capture_output=True,
        text=True,
        check=True,
    )
    fields = completed.stdout.strip().split(",")
    if len(fields) < 2:
        raise RuntimeError(f"cannot read video geometry from {path}")
    width, height = int(fields[0]), int(fields[1])
    if width % 2 or height % 2:
        raise RuntimeError("yuv420p requires even width and height")
    return width, height


def normalize_pair(
    frame_a: np.ndarray, frame_b: np.ndarray, width: int, height: int
) -> tuple[np.ndarray, np.ndarray]:
    """Return a pair whose luma rows share a mean and contrast.

    Both inputs are flat ``uint8`` yuv420p frames. The returned arrays are new
    buffers; the inputs are not modified.
    """
    y_size = width * height
    c_size = (width // 2) * (height // 2)
    expected = y_size + 2 * c_size
    if frame_a.size != expected or frame_b.size != expected:
        raise ValueError("frame size does not match the declared geometry")

    out_a = frame_a.copy()
    out_b = frame_b.copy()

    luma_a = out_a[:y_size].reshape(height, width).astype(np.float32)
    luma_b = out_b[:y_size].reshape(height, width).astype(np.float32)
    mean_a = luma_a.mean(axis=1)
    mean_b = luma_b.mean(axis=1)
    std_a = luma_a.std(axis=1)
    std_b = luma_b.std(axis=1)
    target_mean = (mean_a + mean_b) * 0.5
    target_std = (std_a + std_b) * 0.5
    gain_a = target_std / np.maximum(std_a, 1e-6)
    gain_b = target_std / np.maximum(std_b, 1e-6)

    luma_a = (luma_a - mean_a[:, None]) * gain_a[:, None] + target_mean[:, None]
    luma_b = (luma_b - mean_b[:, None]) * gain_b[:, None] + target_mean[:, None]
    out_a[:y_size] = np.clip(luma_a, 0, 255).astype(np.uint8).reshape(-1)
    out_b[:y_size] = np.clip(luma_b, 0, 255).astype(np.uint8).reshape(-1)

    # Chroma rows share the luma row gain. Scaling around 128 keeps a neutral
    # chroma sample neutral and preserves the colour ratios of the scene.
    for plane in (y_size, y_size + c_size):
        chroma_a = out_a[plane : plane + c_size].reshape(height // 2, width // 2)
        chroma_b = out_b[plane : plane + c_size].reshape(height // 2, width // 2)
        scaled_a = 128.0 + (chroma_a.astype(np.float32) - 128.0) * gain_a[::2, None]
        scaled_b = 128.0 + (chroma_b.astype(np.float32) - 128.0) * gain_b[::2, None]
        out_a[plane : plane + c_size] = np.clip(scaled_a, 0, 255).astype(np.uint8).reshape(-1)
        out_b[plane : plane + c_size] = np.clip(scaled_b, 0, 255).astype(np.uint8).reshape(-1)

    return out_a, out_b


def _write_frames(encoder, frames: np.ndarray) -> None:
    try:
        encoder.stdin.write(frames.tobytes())
    except BrokenPipeError as exc:
        raise RuntimeError("the encoder stopped before all frames were written") from exc


def pump_frames(decoder, encoder, width: int, height: int) -> int:
    """Read decoded frames, normalise pairs, and feed the encoder."""
    frame_size = width * height * 3 // 2
    carry: np.ndarray | None = None
    written = 0

    while True:
        chunk = decoder.stdout.read(frame_size * CHUNK_FRAMES)
        if not chunk:
            break
        usable = len(chunk) - len(chunk) % frame_size
        if usable == 0:
            break
        frames = np.frombuffer(chunk[:usable], dtype=np.uint8).reshape(-1, frame_size)
        if carry is not None:
            frames = np.concatenate((carry[None, :], frames), axis=0)
            carry = None
        if len(frames) % 2:
            carry = frames[-1].copy()
            frames = frames[:-1]

        output = np.empty_like(frames)
        for index in range(0, len(frames), 2):
            output[index], output[index + 1] = normalize_pair(
                frames[index], frames[index + 1], width, height
            )
        _write_frames(encoder, output)
        written += len(output)

    if carry is not None:
        # A trailing unpaired frame has no partner; pass it through unchanged.
        _write_frames(encoder, carry[None, :])
        written += 1
    return written


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="normalise per-row exposure flicker in a high-speed video"
    )
    parser.add_argument("input", help="source video")
    parser.add_argument("output", help="destination MP4")
    parser.add_argument(
        "--fps",
        type=float,
        default=None,
        help="resample to this rate after normalisation (for example 180)",
    )
    parser.add_argument("--crf", type=int, default=DEFAULT_CRF)
    parser.add_argument("--preset", default=DEFAULT_PRESET)
    return parser


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    if shutil.which("ffmpeg") is None or shutil.which("ffprobe") is None:
        print("error: ffmpeg and ffprobe must be on PATH", file=sys.stderr)
        return 2

    width, height = probe_size(args.input)

    decoder = subprocess.Popen(
        [
            "ffmpeg",
            "-v",
            "error",
            "-i",
            args.input,
            "-vf",
            "format=yuv420p",
            "-f",
            "rawvideo",
            "-pix_fmt",
            "yuv420p",
            "-",
        ],
        stdout=subprocess.PIPE,
    )
    encoder_command = [
        "ffmpeg",
        "-v",
        "error",
        "-y",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "yuv420p",
        "-s",
        f"{width}x{height}",
        "-r",
        str(NOMINAL_INPUT_FPS),
        "-i",
        "-",
    ]
    if args.fps:
        encoder_command += ["-vf", f"fps={args.fps:g}"]
    encoder_command += [
        "-c:v",
        "libx264",
        "-crf",
        str(args.crf),
        "-preset",
        args.preset,
        "-pix_fmt",
        "yuv420p",
        args.output,
    ]
    encoder = subprocess.Popen(encoder_command, stdin=subprocess.PIPE)

    try:
        written = pump_frames(decoder, encoder, width, height)
    except RuntimeError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    finally:
        if encoder.stdin is not None:
            encoder.stdin.close()
        encoder.wait()
        decoder.kill()
        if decoder.stdout is not None:
            decoder.stdout.close()
        decoder.wait()

    if encoder.returncode != 0:
        print(f"error: ffmpeg exited {encoder.returncode}", file=sys.stderr)
        return 1
    print(f"wrote {args.output}: {written} frame(s) processed", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
"""Render a printable checkerboard for camera intrinsic calibration.

The default pattern is ten by seven squares, which gives nine by six inner
corners: the lattice that ``p4-calib`` and OpenCV expect. The board is laid out
on a 1920x1080 canvas with a white margin, and the pattern fills a configurable
fraction of the usable area.

Why not fill the frame edge to edge? A full-bleed board leaves almost no
vertical aim tolerance when the phone is tilted during a sweep. A view that
slides out of frame silently disappears from the calibration, which can leave
a subset that constrains the focal length poorly. The default scale trades a
smaller pixel size for enough tolerance to complete the sweep.

The output is a plain RGB PNG written with the standard library. The physical
square size is whatever the printed page produces; pass that edge length in
metres to ``p4-calib`` with ``--square``.
"""

from __future__ import annotations

import argparse
import struct
import zlib
from pathlib import Path

DEFAULT_WIDTH = 1920
DEFAULT_HEIGHT = 1080
DEFAULT_COLS = 10
DEFAULT_ROWS = 7
DEFAULT_SCALE = 0.75
DEFAULT_MARGIN = 40
WHITE = 255
BLACK = 0


def layout(
    width: int,
    height: int,
    cols: int,
    rows: int,
    scale: float,
    margin: int,
) -> tuple[int, int, int, int, int]:
    """Return ``(square_px, origin_x, origin_y, board_width, board_height)``."""
    if width <= 2 * margin or height <= 2 * margin:
        raise ValueError("the margin leaves no drawable area")
    if cols < 2 or rows < 2:
        raise ValueError("a checkerboard needs at least two squares per axis")
    if not 0.0 < scale <= 1.0:
        raise ValueError("scale must be in (0, 1]")
    available_w = int((width - 2 * margin) * scale)
    available_h = int((height - 2 * margin) * scale)
    square = min(available_w // cols, available_h // rows)
    if square < 1:
        raise ValueError("the requested board does not fit")
    board_w = square * cols
    board_h = square * rows
    origin_x = (width - board_w) // 2
    origin_y = (height - board_h) // 2
    return square, origin_x, origin_y, board_w, board_h


def render_rgb(
    width: int,
    height: int,
    cols: int,
    rows: int,
    scale: float,
    margin: int,
) -> bytearray:
    """Build the RGB pixel buffer, top-left square white."""
    square, origin_x, origin_y, board_w, _ = layout(
        width, height, cols, rows, scale, margin
    )
    white_run = bytes((WHITE, WHITE, WHITE)) * square
    black_run = bytes((BLACK, BLACK, BLACK)) * square
    left = bytes((WHITE, WHITE, WHITE)) * origin_x
    right = bytes((WHITE, WHITE, WHITE)) * (width - origin_x - board_w)

    scanlines = bytearray()
    for row in range(rows):
        row_bytes = bytearray(left)
        for col in range(cols):
            row_bytes.extend(white_run if (row + col) % 2 == 0 else black_run)
        row_bytes.extend(right)
        for _ in range(square):
            scanlines.extend(row_bytes)

    blank = bytes((WHITE, WHITE, WHITE)) * width
    top = bytearray()
    for _ in range(origin_y):
        top.extend(blank)
    bottom = bytearray()
    for _ in range(height - origin_y - square * rows):
        bottom.extend(blank)
    return top + scanlines + bottom


def _chunk(kind: bytes, payload: bytes) -> bytes:
    return (
        struct.pack(">I", len(payload))
        + kind
        + payload
        + struct.pack(">I", zlib.crc32(kind + payload) & 0xFFFFFFFF)
    )


def encode_png(width: int, height: int, rgb: bytes) -> bytes:
    """Wrap an RGB buffer in a PNG container."""
    if len(rgb) != width * height * 3:
        raise ValueError("pixel buffer does not match the image geometry")
    stride = width * 3
    raw = bytearray()
    for row in range(height):
        raw.append(0)  # filter type: none
        start = row * stride
        raw.extend(rgb[start : start + stride])
    header = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    return (
        b"\x89PNG\r\n\x1a\n"
        + _chunk(b"IHDR", header)
        + _chunk(b"IDAT", zlib.compress(bytes(raw), 9))
        + _chunk(b"IEND", b"")
    )


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="render a checkerboard PNG for camera calibration"
    )
    parser.add_argument(
        "--out",
        type=Path,
        default=Path("checkerboard_9x6.png"),
        help="output PNG (default: checkerboard_9x6.png)",
    )
    parser.add_argument("--width", type=int, default=DEFAULT_WIDTH)
    parser.add_argument("--height", type=int, default=DEFAULT_HEIGHT)
    parser.add_argument("--cols", type=int, default=DEFAULT_COLS)
    parser.add_argument("--rows", type=int, default=DEFAULT_ROWS)
    parser.add_argument(
        "--scale",
        type=float,
        default=DEFAULT_SCALE,
        help=f"fraction of the usable canvas used by the board "
        f"(default: {DEFAULT_SCALE:g})",
    )
    parser.add_argument(
        "--margin",
        type=int,
        default=DEFAULT_MARGIN,
        help=f"white border in pixels (default: {DEFAULT_MARGIN})",
    )
    return parser


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    square, origin_x, origin_y, board_w, board_h = layout(
        args.width, args.height, args.cols, args.rows, args.scale, args.margin
    )
    pixels = render_rgb(
        args.width, args.height, args.cols, args.rows, args.scale, args.margin
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_bytes(encode_png(args.width, args.height, pixels))
    print(
        f"wrote {args.out}: {args.width}x{args.height}, "
        f"{args.cols}x{args.rows} squares ({args.cols - 1}x{args.rows - 1} "
        f"inner corners), {square} px squares, "
        f"board {board_w}x{board_h} px at ({origin_x}, {origin_y})"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

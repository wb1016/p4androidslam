"""Host tests for the standalone tools.

These tests exercise pure helpers only: the checkerboard raster and PNG
container, archive marker validation, and the row-normalisation math. They do
not require ffmpeg.
"""

from __future__ import annotations

import importlib.util
import json
import struct
import tempfile
import unittest
import zlib
from pathlib import Path

TOOLS = Path(__file__).resolve().parents[1]


def _load(name: str):
    spec = importlib.util.spec_from_file_location(name, TOOLS / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


checkerboard = _load("make_checkerboard")
compress = _load("compress_session_videos")


class CheckerboardTests(unittest.TestCase):
    def test_layout_is_centered_and_even(self):
        square, ox, oy, board_w, board_h = checkerboard.layout(
            200, 120, 10, 7, 0.75, 10
        )
        self.assertGreater(square, 0)
        self.assertEqual(board_w, square * 10)
        self.assertEqual(board_h, square * 7)
        self.assertEqual(ox, (200 - board_w) // 2)
        self.assertEqual(oy, (120 - board_h) // 2)

    def test_raster_starts_white_and_alternates(self):
        width, height = 80, 60
        pixels = checkerboard.render_rgb(width, height, 10, 7, 0.75, 5)
        self.assertEqual(len(pixels), width * height * 3)
        square, ox, oy, _, _ = checkerboard.layout(
            width, height, 10, 7, 0.75, 5
        )

        def pixel(x, y):
            offset = (y * width + x) * 3
            return tuple(pixels[offset : offset + 3])

        self.assertEqual(pixel(0, 0), (255, 255, 255))
        self.assertEqual(pixel(ox + square // 2, oy + square // 2), (255, 255, 255))
        self.assertEqual(
            pixel(ox + square + square // 2, oy + square // 2), (0, 0, 0)
        )

    def test_png_header_and_payload(self):
        width, height = 64, 48
        pixels = checkerboard.render_rgb(width, height, 8, 6, 0.75, 4)
        png = checkerboard.encode_png(width, height, pixels)
        self.assertEqual(png[:8], b"\x89PNG\r\n\x1a\n")
        length, kind = struct.unpack(">I4s", png[8:16])
        self.assertEqual(kind, b"IHDR")
        self.assertEqual(length, 13)
        found_width, found_height, depth, colour = struct.unpack(
            ">IIBB", png[16:26]
        )
        self.assertEqual((found_width, found_height), (width, height))
        self.assertEqual((depth, colour), (8, 2))

        offset = 8
        idat = b""
        while offset < len(png):
            length, kind = struct.unpack(">I4s", png[offset : offset + 8])
            payload = png[offset + 8 : offset + 8 + length]
            if kind == b"IDAT":
                idat += payload
            offset += 12 + length
        raw = zlib.decompress(idat)
        self.assertEqual(len(raw), height * (width * 3 + 1))


class ArchiveMarkerTests(unittest.TestCase):
    def test_human_units(self):
        self.assertEqual(compress.human_bytes(0), "0.0 B")
        self.assertEqual(compress.human_bytes(1536), "1.5 KiB")
        self.assertEqual(compress.human_bitrate(35_000_000), "35.0 Mbps")
        self.assertEqual(compress.human_bitrate(None), "unknown bitrate")

    def test_marker_round_trip(self):
        with tempfile.TemporaryDirectory() as directory:
            video = Path(directory) / "clip.mp4"
            video.write_bytes(b"x" * 128)
            compress.write_marker(
                video,
                {
                    "source_name": "clip.mp4",
                    "source_size": 4096,
                    "source_mtime_ns": 123,
                    "source_bitrate_bps": 40_000_000,
                    "output_bitrate_bps": 20_000_000,
                },
            )
            marker = compress.read_output_marker(video)
            self.assertIsNotNone(marker)
            self.assertEqual(marker["output_size"], 128)
            self.assertEqual(marker["recipe"]["fps"], 240)
            self.assertTrue(marker["retimed"])

            video.write_bytes(b"x" * 129)
            self.assertIsNone(compress.read_output_marker(video))

    def test_copy_marker_checks_source_identity(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "source.mp4"
            output = Path(directory) / "source.crf20.mp4"
            source.write_bytes(b"a" * 64)
            output.write_bytes(b"b" * 32)
            source_stat = source.stat()
            compress.write_marker(
                output,
                {
                    "source_name": source.name,
                    "source_size": source_stat.st_size,
                    "source_mtime_ns": source_stat.st_mtime_ns,
                    "source_bitrate_bps": 50_000_000,
                    "output_bitrate_bps": 20_000_000,
                },
            )
            self.assertIsNotNone(compress.read_copy_marker(source, output))
            source.write_bytes(b"a" * 65)
            self.assertIsNone(compress.read_copy_marker(source, output))


class RowNormalisationTests(unittest.TestCase):
    def setUp(self):
        try:
            import numpy  # noqa: F401
        except ImportError:
            self.skipTest("numpy is not installed")

    def test_pair_rows_share_mean_and_contrast(self):
        import numpy as np

        width, height = 8, 4
        y_size = width * height
        c_size = (width // 2) * (height // 2)
        rows = np.arange(height, dtype=np.float32)[:, None]
        base = np.broadcast_to(rows * 10.0, (height, width))
        frame_a = np.zeros(y_size + 2 * c_size, dtype=np.uint8)
        frame_b = np.zeros_like(frame_a)
        frame_a[:y_size] = np.clip(base - 8.0, 0, 255).astype(np.uint8).reshape(-1)
        frame_b[:y_size] = np.clip(base + 8.0, 0, 255).astype(np.uint8).reshape(-1)
        frame_a[y_size:] = 128
        frame_b[y_size:] = 128

        out_a, out_b = _load("deflicker_rows").normalize_pair(
            frame_a, frame_b, width, height
        )
        luma_a = out_a[:y_size].reshape(height, width).astype(np.float32)
        luma_b = out_b[:y_size].reshape(height, width).astype(np.float32)
        np.testing.assert_allclose(luma_a.mean(axis=1), luma_b.mean(axis=1), atol=1.0)
        self.assertEqual(out_a.shape, frame_a.shape)


if __name__ == "__main__":
    unittest.main()

"""Round-trip tests for the documented dataset formats.

Run with:
    python3 -m unittest discover -s tools/tests -v
"""

from __future__ import annotations

import json
import sys
import tempfile
import unittest
from pathlib import Path

TOOLS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS))

import synthetic_session as synth  # noqa: E402


class SyntheticSessionTest(unittest.TestCase):
    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory()
        self.root = Path(self._tmp.name) / "synthetic_session"
        self.paths = synth.generate_session(
            self.root, duration_s=0.5, odr_hz=400, phone_hz=100, gt_hz=10
        )

    def tearDown(self) -> None:
        self._tmp.cleanup()

    def test_layout_and_required_files(self) -> None:
        for key in (
            "phone_csv",
            "phone_meta",
            "p4_raw",
            "p4_fused",
            "p4_meta",
            "gt_csv",
        ):
            self.assertTrue(self.paths[key].is_file(), key)

    def test_phone_csv_round_trip(self) -> None:
        rows = synth.read_phone_csv(self.paths["phone_csv"])
        self.assertEqual(len(rows), 100)
        gyro_rows = [r for r in rows if r["gx_dps"] is not None]
        accel_rows = [r for r in rows if r["ax_g"] is not None]
        self.assertEqual(len(gyro_rows), 50)
        self.assertEqual(len(accel_rows), 50)
        self.assertTrue(all(r["ax_g"] is None for r in gyro_rows))
        self.assertTrue(all(r["gx_dps"] is None for r in accel_rows))
        self.assertTrue(all(r["ts_gps_ns"] > 0 for r in rows))
        self.assertTrue(all(r["ts_mono_ns"] <= r["ts_ntp_ns"] + 1 for r in rows))

    def test_raw_binary_round_trip(self) -> None:
        parsed = synth.read_binary(self.paths["p4_raw"])
        self.assertEqual(parsed["header"]["magic"], synth.RAW_MAGIC)
        self.assertEqual(parsed["header"]["format_version"], 1)
        self.assertEqual(parsed["header"]["record_size"], 44)
        self.assertEqual(parsed["header"]["imu_name"], "ICM-45686")
        self.assertTrue(parsed["finalized"])
        self.assertTrue(parsed["sequence_continuous"])
        self.assertEqual(parsed["footer"]["record_count"], 200)
        self.assertEqual(len(parsed["records"]), 200)
        self.assertEqual(parsed["records"][0]["seq"], 0)
        self.assertEqual(parsed["records"][-1]["seq"], 199)
        self.assertAlmostEqual(parsed["records"][0]["accel_g"][2], 1.0)
        self.assertAlmostEqual(parsed["records"][0]["gyro_dps"][2], 30.0)

    def test_fused_binary_round_trip(self) -> None:
        parsed = synth.read_binary(self.paths["p4_fused"])
        self.assertEqual(parsed["header"]["magic"], synth.FUSED_MAGIC)
        self.assertEqual(parsed["header"]["record_size"], 32)
        self.assertEqual(len(parsed["records"]), 200)
        q = parsed["records"][0]["quat"]
        self.assertAlmostEqual(q[0], 1.0)
        self.assertAlmostEqual(sum(v * v for v in q), 1.0, places=5)

    def test_meta_required_fields(self) -> None:
        p4 = json.loads(self.paths["p4_meta"].read_text())
        phone = json.loads(self.paths["phone_meta"].read_text())
        for field in (
            "format",
            "fused_format",
            "fw_version",
            "imu",
            "clock_source",
            "sd",
            "calibration",
            "odr_hz",
            "rate_source",
            "sample_period_ns",
            "time_base",
            "ntp",
            "raw_records",
            "fused_records",
            "morse_rx",
            "finalized",
        ):
            self.assertIn(field, p4)
        self.assertEqual(p4["format"], "imu_raw.bin-v1")
        self.assertEqual(p4["sd"]["bus"], "iomux")
        for field in (
            "format",
            "device",
            "handshake_ok",
            "ntp_ok",
            "start_boundary_utc_ns",
            "video_start_utc_ns",
            "morse_rx",
        ):
            self.assertIn(field, phone)
        self.assertEqual(phone["format"], "phone-session-v0")

    def test_gt_csv_round_trip(self) -> None:
        lines = self.paths["gt_csv"].read_text().splitlines()
        self.assertEqual(lines[0], ",".join(synth.GT_COLUMNS))
        self.assertEqual(len(lines), 6)  # header + 5 samples
        cells = lines[1].split(",")
        self.assertEqual(len(cells), 8)
        self.assertEqual(int(cells[0]), 1_700_000_000_000_000_000)
        self.assertAlmostEqual(sum(float(v) ** 2 for v in cells[1:5]), 1.0, places=6)

    def test_truncated_file_keeps_complete_prefix(self) -> None:
        data = self.paths["p4_raw"].read_bytes()
        damaged = self.root / "p4" / "truncated.bin"
        # Remove the footer and half of the last record.
        damaged.write_bytes(data[: -synth.FOOTER_SIZE - 20])
        parsed = synth.read_binary(damaged)
        self.assertFalse(parsed["finalized"])
        self.assertEqual(len(parsed["records"]), 199)
        self.assertTrue(parsed["sequence_continuous"])

    def test_sequence_break_stops_at_first_gap(self) -> None:
        records = [
            synth.pack_raw_record(0, 100, (0, 0, 0), (0, 0, 1)),
            synth.pack_raw_record(1, 200, (0, 0, 0), (0, 0, 1)),
            synth.pack_raw_record(3, 300, (0, 0, 0), (0, 0, 1)),
        ]
        path = synth.write_binary(
            self.root / "p4" / "gap.bin",
            magic=synth.RAW_MAGIC,
            record_size=synth.RAW_RECORD_SIZE,
            records=records,
        )
        parsed = synth.read_binary(path)
        self.assertFalse(parsed["sequence_continuous"])
        self.assertEqual([r["seq"] for r in parsed["records"]], [0, 1])
        self.assertGreater(parsed["damaged_bytes"], 0)

    def test_header_validation(self) -> None:
        bad = self.root / "p4" / "bad.bin"
        bad.write_bytes(b"not a p4 log")
        with self.assertRaises(ValueError):
            synth.read_binary(bad)


if __name__ == "__main__":
    unittest.main()

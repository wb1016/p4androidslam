# Analysis pipeline

This package turns a recorded session into a dataset: it ingests the phone and
P4 logs, aligns their clocks, prepares the inertial input for the visual
estimator, checks the resulting ground truth, resamples every stream onto the
P4 timeline, and writes shards plus quality reports.

It is the Python half of the composer. The C++ half (`p4-vio`) produces
`composer/gt_orientation.csv`; this package consumes that file and never
substitutes the phone IMU for the P4 ground-truth stream.

## Install

With `uv` (recommended):

```bash
cd composer/analysis
uv venv .venv --python 3.12
uv pip install -e ".[dev]"
.venv/bin/python -m pytest tests/ -q
```

With plain `pip`:

```bash
python3 -m venv .venv
. .venv/bin/activate
pip install -e ".[dev]"
pytest tests/ -q
```

Dependencies are NumPy and, optionally, `h5py` for HDF5 shards. `pytest` is
the only test dependency. The package requires Python 3.10 or newer.

## Pipeline stages

`p4slam-pipeline SESSION [P4-VIO]` runs these stages in order:

| Stage | What it does | Artifacts |
|---|---|---|
| `ingest` | validates the layout, repairs crashed binary logs, hashes inputs | repair summary and SHA-256 hashes in the pipeline artifact map; `acceptance.json` is written later |
| `clock` | acoustic tie seed, gyro cross-correlation, clock model | `composer/vio_imu.csv`, clock fields in `qa_report.json` |
| `vio` | runs `p4-vio`, then the acceptance gates | `gt_orientation.csv`, `vio_init.json`, `t_bc0_online.json`, `acceptance.json` |
| `extrinsic` | hand-eye GT-versus-filter cross-check | `t_bc0_refine.json` |
| `export` | slerp/linear resampling onto the P4 grid | `dataset-NNNN.npz` |
| `benchmark` | yaw-drift-aware orientation metrics | `benchmark.json` |
| `qa` | sync, coverage, metadata, gravity checks | `qa_report.json` |

`--stop-after STAGE` cuts the run after a named stage. `--stop-after clock` is
the useful cut for a calibration sweep: it produces the clock model, the VIO
IMU input, and a QA report without requiring a VIO binary.

The clock model maps a stream through

```
t_common = t_stream + offset_ns + drift * (t_stream - t0_ns)
```

The pipeline fits the phone-to-P4 relation with the rotation-invariant gyro
magnitude, because the two devices are rigidly mounted at an unknown relative
rotation. When the P4 stamps are boot-relative, the start boundary or acoustic
tie supplies the coarse seed first.

## Synthetic quick start

No hardware is needed to exercise the whole pipeline:

```bash
cd composer/analysis
.venv/bin/p4slam-synthetic --out /tmp/p4slam-synth
.venv/bin/p4slam-pipeline \
    /tmp/p4slam-synth/synthetic_ICM-45686 --stop-after clock
```

That writes the session, recovers the injected P4 clock offset and drift, and
produces `composer/vio_imu.csv` and `composer/qa_report.json`. To run the VIO
and later stages, provide a built `p4-vio` binary and a session video:

```bash
.venv/bin/p4slam-pipeline /path/to/session ../build/p4-vio
```

The CLI defaults to `composer/config/rvio2-p4slam.yaml`; when that file does
not exist it uses the shipped `rvio2-p4slam.example.yaml` and says so.

## Commands

| Command | Purpose |
|---|---|
| `p4slam-pipeline` | run the stages above |
| `p4slam-synthetic` | generate a self-contained synthetic session |
| `p4slam-pair` | score a phone session against a recorder session |
| `p4slam-merge` | hardlink/symlink/copy the device halves into one session |
| `p4slam-xval` | GT versus pure gyro strapdown |
| `p4slam-video-integrity` | green/black/frozen frame scan and texture screen |
| `p4slam-static-init-sim` | replay the VIO static-init decision offline |
| `p4slam-gt-diag` | explain a bad GT: gravity, filter agreement, rate axes |
| `p4slam-tbc0-measure` | build `Camera.T_BC0` from a mechanical measurement |
| `p4slam-tbc0-iterate` | refine the seed from a completed run |
| `p4slam-compare-calib` | check that independent calibration sweeps agree |

Every command has `--help`.

## Data contracts

The authoritative format description is
[`../../docs/dataset-format.md`](../../docs/dataset-format.md). It covers the
session layout, the phone CSV and metadata, the P4 binary headers/records and
footer, the composer CSVs, and the dataset shards.

Binary ingest keeps the longest complete, sequence-continuous prefix. A valid
footer count is authoritative; a damaged tail is removed and a valid footer is
preserved. The repaired file is what later stages read.

## Calibration workflow

The full procedure, including rejection thresholds and repeatability checks, is
in [`../../docs/calibration.md`](../../docs/calibration.md). In short: record a
checkerboard sweep in the capture mode, run `p4-calib` (see
[`../README.md`](../README.md)), compare at least two independent fits with
`p4slam-compare-calib`, write the intrinsics into
`../config/rvio2-p4slam.yaml`, then seed `Camera.T_BC0` with
`p4slam-tbc0-measure` or refine it with `p4slam-tbc0-iterate`.

`p4slam-tbc0-measure` uses OpenCV camera axes: `x` right in the image, `y`
down, `z` into the scene. Its `R_ic` columns are the camera axes expressed in
IMU coordinates, and `t_ic` is the camera optical centre in the IMU frame. It
rejects left-handed axis input, writes both `Camera.T_BC0` and
`Camera.T_BC0_GT`, and can set the calibration freeze.

## Acceptance and QA

`acceptance.json` contains every gate result, its numbers, and its thresholds.
A failed gate raises `SessionRejected`; the GT is moved to
`gt_orientation.rejected.csv` so it cannot be mistaken for accepted data.
`--no-gates`, `--allow-poor-video`, and `--allow-bad-gt` record the same
numbers and continue, for deliberate regression work. The gate thresholds and
control flags are listed in [`../../docs/pipeline.md`](../../docs/pipeline.md).

Position jumps are recorded in `position_reasons` but do not reject an
orientation-only GT by default. Use `--position-policy reject` for the strict
behavior.

`qa_report.json` collects P4 metadata provenance, dropout and coverage
statistics, the clock/acoustic cross-check, video integrity, the GT floor, and
all flags. An empty flag list is written as `["ok"]`.

`benchmark.json` reports absolute geodesic error, windowed relative
orientation error, roll/pitch/yaw errors, and yaw drift in degrees per minute.
Absolute yaw error is not meaningful for a six-axis filter, so use the windowed
number for orientation agreement and the drift number for yaw behavior.

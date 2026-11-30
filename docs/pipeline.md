# Pipeline

The analysis pipeline turns a raw session into aligned, evaluated dataset
artifacts. It is the Python package under `composer/analysis/`. The C++
front-end `p4-vio` is invoked by the `vio` stage; the analysis never substitutes
a different estimator.

## Stages

`p4slam-pipeline SESSION [P4-VIO]` runs the stages in order:

| Stage | Input | Output |
|---|---|---|
| `ingest` | session directory | repaired binary logs, checksums, layout validation |
| `clock` | phone CSV, P4 raw log, both metadata files | `composer/vio_imu.csv`, clock fields in `qa_report.json` |
| `vio` | `vio_imu.csv`, video, settings | `composer/gt_orientation.csv`, `vio_init.json`, `t_bc0_online.json`, `acceptance.json` |
| `extrinsic` | GT and on-board VQF stream resampled on the P4 grid | `composer/t_bc0_refine.json` |
| `export` | GT, VQF, raw IMU on the common grid | `dataset-NNNN.npz` |
| `benchmark` | GT and VQF orientation | `benchmark.json` |
| `qa` | every artifact and metadata document | `qa_report.json` |

`--stop-after STAGE` cuts the run after that stage. `--stop-after clock` is the
usual calibration cut: it produces the clock model and `vio_imu.csv` without
needing a VIO binary. A missing VIO binary is an error whenever the run has to
reach the `vio` stage.

## Clock alignment

### Acoustic seed

The two recorders exchange a request and an acknowledgement. Let `t1` and `t2`
be the phone emission and P4 reception of the request, and `t3` and `t4` the P4
emission and phone reception of the acknowledgement. The path-delay-free
offset is

```
theta = ((t1 - t2) + (t4 - t3)) / 2
```

Start and stop exchanges provide two offsets; their slope over the session is a
coarse drift estimate. If only one direction was heard, the one-way tie is used
and the air-path delay remains.

The coarse seed for the gyro fit uses, in order:

1. `start_boundary`: the same 500 ms boundary rule on both devices makes the
   difference exact to the pre-UTC grid ambiguity;
2. acoustic ties, two-way if complete;
3. zero, valid only when both bases already agree.

### Gyro fit

The two devices are rigidly mounted at an unknown relative rotation. The fit
therefore correlates the rotation-invariant gyro magnitude, not per-axis
signals. A windowed search finds the lag; an affine model is fitted over the
windows:

```
t_common = t_stream + offset_ns + drift * (t_stream - t0_ns)
```

The fit reports offset, drift in ppm, and RMS residual. A UTC column that
contains a backward step is rebuilt from the monotonic column plus the final
segment's offset before fitting. The current phone recorder pins its UTC base
at session start, so this path mainly guards older or externally produced logs.

### VIO input

`composer/vio_imu.csv` is the P4 inertial stream re-stamped onto the common
timeline, using the nine-column phone CSV layout. The front-end reads this
file. If it is missing, `p4-vio` refuses to run; it never falls back to the
phone IMU.

## Clock-mapped input and frame anchor

The front-end resolves video frame zero in this order:

1. explicit `--video-t0-ns`;
2. `phone/meta.json` field `video_start_utc_ns`, the recording-start stamp;
3. `start_boundary_utc_ns`;
4. the first IMU sample.

Frame timestamps come from the video presentation timestamps relative to that
anchor. The recording-start stamp is not a per-frame hardware timestamp; the
PTS sequence supplies the frame spacing, and the anchor places frame zero on
the common timeline. The estimator writes poses on the same timeline as
`composer/vio_imu.csv`.

## Acceptance gates

Every gate writes its numbers and thresholds into `acceptance.json`. A failed
pre-VIO video gate stops the run before VIO. A failed post-VIO gate raises a
rejection and moves the GT to `gt_orientation.rejected.csv` so it cannot be
mistaken for accepted data.

| Gate | Threshold | Catches |
|---|---|---|
| video integrity | ≤1% green and ≤1% black frames | encoder artifacts, unfilled buffers |
| texture | ≤10% feature-poor frames, ≤2 s longest run | blank walls, defocus, underexposure |
| VIO log | ≤5% feature-loss events, ≤1 s continuous | tracking loss |
| static init | window must pass the stillness policy | world frame initialized from motion |
| extrinsic | translation norm ≤0.2 m, time offset ≤20 ms, ≤45° from seed | online calibration outside the mount |
| GT floor | median gravity error ≤2° on still segments | smooth but gravity-wrong attitude |
| GT gravity | median GT-versus-VQF gravity offset ≤15° | the same failure without a still segment |
| continuity | ≤20°/frame, ≤0.25 s gap, 0 non-finite rows | jumps, gaps, invalid rows |
| position jump | >0.25 m/frame is flagged by default | translation divergence |

Position jumps are recorded in `position_reasons`. By default they do not
reject an orientation GT, because a monocular translation channel can diverge
while attitude remains usable. `--position-policy reject` makes a position jump
fatal.

The control flags are:

| Flag | Effect |
|---|---|
| `--no-gates` | Record gate results but do not reject |
| `--allow-poor-video` | Continue past a failed video/texture gate |
| `--allow-bad-gt` | Keep a GT that fails a post-VIO gate |
| `--reuse-gt` | Use an existing GT instead of rerunning VIO |
| `--no-video-check` | Skip the video integrity and texture scan |
| `--position-policy flag\|reject` | Select the position-jump policy |

`--allow-*` is for deliberate regression work. The artifact still records the
failure.

## Extrinsic cross-check

The `extrinsic` stage resamples GT and the on-board VQF orientation onto the P4
grid and estimates the hand-eye rotation between them. Both describe the same
P4 body, so a healthy pair should be near identity. The result is written to
`t_bc0_refine.json`. It is a cross-check and a seed-refinement input, not a
replacement for the camera-IMU calibration.

## Resampling and export

Data are resampled onto the P4 1.6 kHz timestamp grid:

- vectors use linear interpolation;
- quaternions use shortest-arc spherical linear interpolation;
- pairs separated by more than 0.1 s are not bridged;
- rows with a gap are marked invalid and excluded from benchmark statistics.

Shards are written as `dataset-NNNN.npz` on the P4 grid. Every shard contains
the same streams on the same leading length: `ts_ns`, `gyro`, `accel`,
`gt_quat`, `vqf_quat`, and a `valid` mask. Stale shards from an earlier run
with the same prefix are removed so a shorter rerun cannot double-count. The
export module can also write HDF5 when `h5py` is installed; the pipeline CLI
currently writes NPZ.

## Benchmark

`benchmark.json` separates effects that a raw geodesic error mixes together:

- absolute geodesic error: includes yaw drift because the six-axis filter
  has no absolute heading reference;
- windowed relative error: change in orientation over a 1 s window;
- roll, pitch, yaw error: ZYX Euler differences;
- yaw drift: slope of unwrapped yaw error in degrees per minute.

Use the windowed number for drift-free orientation agreement and the drift
number for heading behavior. Absolute yaw error is not a quality metric for a
six-axis filter.

## QA report

`qa_report.json` collects:

- P4 metadata health: queue drop fraction, write errors, grid clamps, rate
  source, zero-record sessions, calibration origin;
- video integrity and texture summary;
- clock fit and acoustic cross-check;
- coverage and dropout statistics for the phone, P4, and GT streams;
- GT floor and gravity checks;
- acceptance gates;
- a `flags` list. An empty list is written as `["ok"]`.

The ingest repair summary and input SHA-256 hashes are returned in the pipeline
artifact map (printed by `p4slam-pipeline`), not embedded in `qa_report.json`.
A flag describes a measured condition and its consequence. It is not a
substitute for reading `acceptance.json` when a run is rejected.

## Running it

Install and test the package from [`../composer/analysis/README.md`](../composer/analysis/README.md).
That README also lists every `p4slam-*` command and the synthetic quick start;
the pipeline defaults to `composer/config/rvio2-p4slam.yaml` and falls back to
the shipped example with a warning. A run with the example is a smoke test, not
calibrated data.

## Session pairing

The recorders write separate directories. `p4slam-pair` scores a candidate pair
using the gyro correlation and the acoustic tie. `p4slam-merge` then builds one
session directory with `phone/`, `p4/`, and a `merge.json` manifest. The default
link mode is hardlink; symlink and copy are available for filesystems that do
not share inodes.

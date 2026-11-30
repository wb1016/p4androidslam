# P4 Android SLAM

A synchronized recorder and offline evaluation pipeline for visual-inertial
data: a 240 fps Android camera, a 1.6 kHz ESP32-P4 inertial sensor, and a
workstation pipeline that produces ground-truth trajectories, quality reports,
and dataset shards.

## What it does

The IMU (inertial measurement unit) is a six-axis gyroscope and
accelerometer. ODR is its output data rate. The P4 is the ESP32-P4
recorder board that samples its IMU at 1.6 kHz, writes binary logs to an SD
card, and runs VQF (a quaternion complementary filter) on the device. The
phone records video and its own lower-rate IMU.

VIO (visual-inertial odometry) turns the video and the P4 inertial stream
into a camera trajectory. GT (ground truth) is the P4 IMU pose: the P4 is
the reference motion sensor. The phone IMU is only a clock bridge; fitting its
gyro against the P4 gyro recovers the offset and drift between the two clocks.
The pipeline never substitutes the phone IMU for the P4 stream.

The recorders coordinate through a two-tone acoustic link. The phone emits
Morse letters through its speaker; the P4 hears them through its microphone and
echoes the same letter. Both sides then start on a 500 ms boundary, using UTC
when the P4 has a valid SNTP time and each device's own clock otherwise. NTP
(network time protocol) is an optional UTC seed on the P4 through the ESP32-C6
radio over SDIO (secure digital input/output); the precise alignment comes
from the acoustic exchange and the gyro fit.

## Status

| Part | State |
|---|---|
| Android 240 fps capture, phone IMU CSV, acoustic link | Working |
| P4 IMU capture, VQF, binary logs, SD provenance | Working |
| Acoustic start/stop with attempt identity | Working |
| Clock alignment and clock-mapped VIO input | Working |
| R-VIO2 front-end and GT side-cars | Working |
| Acceptance gates, QA, benchmark, export | Working |
| Synthetic session and full host test suite | Working |
| LSM6DSV IMU support | Experimental |
| P4 SNTP profile | Optional, hardware-dependent |
| Monocular position channel | Flagged, not trusted by default |

The default firmware profile is SD-only. It has no radio initialization and
no SNTP. The optional `sntp` profile enables the ESP32-C6 link.

## Hardware

| Item | Role |
|---|---|
| Waveshare ESP32-P4-WIFI6 development board | Recorder: ESP32-P4, microSD, ES8311 codec, speaker amplifier, ESP32-C6 |
| p4-carrier | Battery charger, 3.3 V buck, battery monitor, IMU socket, P4 header adapter |
| ICM-45686 IMU module | Primary IMU, 32 kHz external clock |
| LSM6DSV module | Experimental IMU, third-party breakout with the same footprint |
| Android phone with Camera2 constrained high-speed video | 240 fps video and clock bridge |
| microSD card | Session storage on the P4 |
| ESP32-C6 with matching ESP-Hosted firmware | Optional SNTP transport |

## Components

| Directory | Language | Purpose |
|---|---|---|
| `android-recorder/` | Kotlin | Phone capture application |
| `composer/` | C++17 | `p4-vio` front-end and `p4-calib` |
| `composer/analysis/` | Python | Ingest, alignment, QA, export, diagnostics |
| `docs/` | Markdown | Formats, architecture, operations, references |
| `firmware/` | C++ / ESP-IDF | P4 recorder and pure-logic host tests |
| `tools/` | Python | Video archiving, flicker suppression, checkerboard, synthetic sessions |

The on-disk contract is [`docs/dataset-format.md`](docs/dataset-format.md). The
pipeline stages and gates are in [`docs/pipeline.md`](docs/pipeline.md).

## Quick start from a clean clone

Prerequisites vary by component. A workstation build needs CMake, a C++17
compiler, Eigen, OpenCV, Python 3.10+, and ffmpeg. The Android build needs
JDK 17 and Android SDK 34. The firmware target build needs ESP-IDF 6.1 or
newer; the firmware host tests need only a C++ compiler.

### Firmware host tests

```bash
cd firmware
./test/run.sh
```

### Composer

```bash
cd composer
./scripts/build_deps.sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j"$(nproc)"
ctest --test-dir build --output-on-failure
```

### Analysis

```bash
cd composer/analysis
uv venv .venv --python 3.12
uv pip install -e ".[dev]"
.venv/bin/python -m pytest tests/ -q
```

### Android

Create an untracked `android-recorder/local.properties` with `sdk.dir`, then:

```bash
cd android-recorder
./gradlew :app:testDebugUnitTest
./gradlew :app:assembleDebug
```

### Tools

```bash
python3 -m unittest discover -s tools/tests -v
```

## Try it without hardware

The synthetic generator writes a complete phone half and P4 half with a known
clock offset and drift. The clock stage recovers them and writes the
clock-mapped inertial input plus a QA report:

```bash
cd composer/analysis
.venv/bin/p4slam-synthetic --out /tmp/p4slam-synth
.venv/bin/p4slam-pipeline \
    /tmp/p4slam-synth/synthetic_ICM-45686 --stop-after clock
```

No camera or recorder is involved. A full VIO run additionally needs a built
`p4-vio` and a session with a real video:

```bash
.venv/bin/p4slam-pipeline /path/to/session ../build/p4-vio
```

To exercise the whole pipeline without hardware, including a stand-in for the
VIO front-end, run from the repository root:

```bash
python scripts/integration_synthetic.py
```

The shipped settings file contains placeholder intrinsics. A run with it is a
smoke test, not calibrated data. See [`docs/calibration.md`](docs/calibration.md).

## Recording workflow

1. Start the P4 and wait for its two ready beeps.
2. Start the phone app, hold landscape, and press Start.
3. Hold still for the first one to two seconds after recording begins.
4. Move smoothly through rotation and translation, keeping texture in view.
5. Press Stop, hold still until both sides finish, and wait for the P4 to reset.

The full procedure, scene advice, and failure guidance are in
[`docs/recording-guide.md`](docs/recording-guide.md) and
[`docs/troubleshooting.md`](docs/troubleshooting.md).

## Session output

```
{date}_{run}_{imu}/
-   composer/
-   -   acceptance.json
-   -   benchmark.json
-   -   dataset-NNNN.npz
-   -   gt_orientation.csv
-   -   qa_report.json
-   -   t_bc0_online.json
-   -   t_bc0_refine.json
-   -   vio_imu.csv
-   -   vio_init.json
-   -   vio_log.txt
-   p4/
-   -   imu_raw.bin
-   -   meta.json
-   -   vqf_fused.bin
-   phone/
-   -   imu_raw.csv
-   -   meta.json
-   -   video_<width>x<height>_240.mp4
```

The device halves may be written separately and later linked with
`p4slam-pair` and `p4slam-merge`.

## Documentation

| Document | Contents |
|---|---|
| [`docs/architecture.md`](docs/architecture.md) | Roles, data flow, clock layers, frames |
| [`docs/hardware.md`](docs/hardware.md) | Rig board summary, pin map, power, errata |
| [`hardware/README.md`](hardware/README.md) | Custom carrier and ICM module, BOM, power path |
| [`firmware/README.md`](firmware/README.md) | Boot, state machine, acoustic protocol, logging, profiles |
| [`android-recorder/README.md`](android-recorder/README.md) | Device requirements, camera selection, permissions, output |
| [`composer/README.md`](composer/README.md) | `p4-vio`, `p4-calib`, settings, outputs |
| [`composer/analysis/README.md`](composer/analysis/README.md) | Install, stages, commands, synthetic sessions |
| [`tools/README.md`](tools/README.md) | Checkerboard, deflicker, archiving, synthetic fixture |
| [`docs/dataset-format.md`](docs/dataset-format.md) | Exact binary, CSV, JSON, and version contracts |
| [`docs/pipeline.md`](docs/pipeline.md) | Clock fit, VIO, gates, benchmark, QA, export |
| [`docs/calibration.md`](docs/calibration.md) | Intrinsics, `T_BC0`, IMU bias, acceptance |
| [`docs/recording-guide.md`](docs/recording-guide.md) | Operator procedure |
| [`docs/troubleshooting.md`](docs/troubleshooting.md) | Symptoms and fixes |
| [`docs/references.md`](docs/references.md) | Datasheets and upstream projects |

## License

The repository is GPL-3.0-or-later. `p4-vio` links R-VIO2, which is
GPL-3.0-or-later. VQF is MIT; ESP-Hosted and ESP-IDF are Apache-2.0; the
LSM6DSV register behavior derives from public datasheets and the SlimeVR
tracker firmware. See [`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md) and
[`LICENSE`](LICENSE).

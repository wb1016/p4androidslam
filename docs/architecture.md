# Architecture

## What the system produces

A recording session pairs a high-frame-rate phone video with a 1.6 kHz
inertial stream from a separate recorder. The phone video is the visual
input. The recorder's inertial measurement unit (IMU) is the ground-truth
(GT) motion sensor. An offline visual-inertial odometry (VIO) stage turns the
pair into a camera trajectory; analysis then aligns the clocks, resamples every
stream onto one timeline, measures the estimator against the GT IMU, and
writes a dataset.

The system is not a real-time SLAM stack. It is a capture and evaluation
pipeline: the phone records, a microcontroller records, and a workstation does
the estimation and quality control.

## Roles

| Component | Hardware | Responsibility |
|---|---|---|
| Android recorder | phone | 240 fps video, raw phone IMU CSV, UTC/GPS timestamps, acoustic handshake, `phone/meta.json` |
| P4 recorder | ESP32-P4 board | 1.6 kHz raw IMU, on-board VQF orientation, binary logs, acoustic reply, `p4/meta.json` |
| Composer front-end | workstation | R-VIO2 on the clock-mapped P4 stream, `composer/gt_orientation.csv`, static-init and calibration side-cars |
| Analysis pipeline | workstation | ingest and repair, clock fit, acceptance gates, resampling, benchmark, QA, export |
| Tools | workstation | video archiving, flicker suppression, checkerboard generation, synthetic sessions |

The P4 is the Espressif ESP32-P4 microcontroller on the recorder board. The
phone IMU is only a clock bridge: its gyro is correlated against the P4
gyro to recover the offset and drift between the two time domains. It is never
substituted for the P4 stream as ground truth.

## Data flow

```mermaid
flowchart LR
    camera["Phone camera"] --> video["phone/video_*.mp4"]
    phimu["Phone IMU"] --> phcsv["phone/imu_raw.csv"]
    p4imu["P4 IMU"] --> p4raw["p4/imu_raw.bin"]
    p4imu --> vqf["VQF in the logger task"]
    vqf --> p4fused["p4/vqf_fused.bin"]
    phmeta["phone/meta.json"] --> seed["boundary and acoustic seed"]
    p4meta["p4/meta.json"] --> seed
    phcsv --> clock["clock fit"]
    p4raw --> clock
    seed --> clock
    clock --> vioimu["composer/vio_imu.csv"]
    video --> vio["p4-vio (R-VIO2)"]
    vioimu --> vio
    vio --> gt["composer/gt_orientation.csv"]
    vio --> sidecars["composer/vio_init.json<br/>t_bc0_online.json"]
    gt --> post["resample, extrinsic, benchmark, QA"]
    p4fused --> post
    p4raw --> post
    post --> artifacts["acceptance.json<br/>benchmark.json<br/>qa_report.json<br/>dataset-NNNN.npz"]
```

The acoustic link sits above this flow. The phone asks the recorder to start;
both sides record the emission and reception times of the request and its
acknowledgement. Those four timestamps survive in the two `meta.json` files and
seed the clock fit even when the P4 has no UTC time. The VQF stream is not part
of the clock fit; it is used later for the gravity check, the benchmark, and
the extrinsic cross-check.

## Clock layers

The system deliberately keeps several clocks separate:

1. Phone monotonic clock (`elapsedRealtimeNanos`). It never steps and is
   the source of truth for phone sensor timing.
2. Phone UTC clock. Pinned at session start from the monotonic base plus
   the wall clock and NTP offset. Every row is derived from that pinned pair,
   so a wall-clock correction during the take does not step the log. The CSV
   still keeps both columns; the analysis guards against a stepped column in
   an older or inconsistent file.
3. P4 monotonic clock. Time since boot, used for the IMU sample grid.
4. P4 UTC clock. Available only when the optional SNTP profile receives a
   valid reply through the ESP32-C6. It is stepped once at boot; no step is
   allowed mid-session.
5. Common timeline. The analysis maps P4 stamps onto the phone's UTC base
   with

   ```
   t_common = t_p4 + offset_ns + drift * (t_p4 - t0_ns)
   ```

   The start-boundary difference or the acoustic two-way ties supply the
   coarse offset, and a rotation-invariant cross-correlation of the two gyro
   magnitudes refines offset and drift.

The start boundary is the first 500 ms boundary at or after the decoded request
onset plus a four-second guard. Each recorder applies the rule on its own
clock: the phone uses UTC, and the P4 uses UTC only after SNTP. When both bases
are UTC the grids coincide; otherwise the boundary difference is one coarse
offset seed, bounded by the 500 ms grid, and the gyro fit resolves the rest.
The guard leaves time for the acknowledgement and for both recorders to enter
their logging loops.

## Frames and conventions

- Body frame is the P4 IMU frame. All GT poses describe this body.
- World frame is gravity-aligned at initialization, with yaw defined by the
  estimator's initial visual frame.
- Camera frame is OpenCV's: `x` right in the image, `y` down, `z` into the
  scene.
- Quaternions are scalar first `(w, x, y, z)`, unit length, and
  world-from-body. GT output is not conjugated; consumers do not conjugate it
  again.
- `Camera.T_BC0` is the rigid camera-to-IMU transform: `R_ic` maps camera
  vectors into IMU coordinates and `t_ic` is the camera optical centre in the
  IMU frame, in metres.

## Design decisions

- Two recorders, one timeline. The phone has the camera; the P4 has a
  stable, high-rate IMU and a real-time filter. Neither device alone provides
  both.
- P4 IMU is GT. The phone IMU is lower rate and shares a clock with the
  camera, which makes it convenient for alignment but unsuitable as the
  reference motion.
- Acoustic control, not radio. The link uses two audio tones through the
  phone speaker and the P4 microphone. It needs no pairing, no network, and no
  app-level protocol beyond Morse letters.
- One session per boot. The firmware finalizes, drains the stop
  acknowledgement, and resets. This keeps every session's state independent.
- Binary logs with explicit repair. The P4 files have a versioned header,
  fixed record size, sequence numbers, and a footer. A crashed tail is
  truncated to the longest valid prefix rather than guessed.
- No fallback estimator. The composer refuses to run without the
  clock-mapped P4 stream. A phone-only trajectory would hide a broken clock fit
  behind plausible-looking output.
- Quality gates before dataset export. A VIO trajectory that initializes
  from motion, disagrees with gravity, or jumps discontinuously in attitude is
  rejected and moved aside.
- Formats are contracts. Field names, byte layouts, units, and empty-cell
  rules are documented before components are written, so firmware, Android, and
  analysis cannot drift independently.

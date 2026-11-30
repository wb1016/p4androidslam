# Composer front-end (`p4-vio`)

`p4-vio` turns one recorded session into a ground-truth trajectory. It decodes
the phone video, consumes the P4 inertial stream that the analysis pipeline has
already mapped onto the camera timeline, runs the R-VIO2 visual-inertial
estimator, and writes `composer/gt_orientation.csv` next to the session.

The P4 IMU is the ground-truth sensor. The phone IMU is only a clock reference:
the analysis package fits the phone-to-P4 clock offset and drift from the two
gyro streams and emits `composer/vio_imu.csv`, which is the file this program
reads by default. If that clock-mapped file is missing, the front-end refuses
to run rather than substituting the phone IMU.

## Build

Dependencies:

- CMake 3.16 or newer and a C++17 compiler
- Eigen 3.4 (header-only)
- OpenCV 4.x: `core`, `imgproc`, `features2d`, `calib3d`
- `ffmpeg` on `PATH` (video decoding is done by the executable, not by OpenCV)

`scripts/build_deps.sh` downloads and builds the pinned Eigen 3.4.0 and
OpenCV 4.10.0 under `composer/deps/`. Set `P4VIO_SKIP_OPENCV=1` to install only
Eigen and use a system OpenCV instead.

```bash
cd composer
./scripts/build_deps.sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j"$(nproc)"
ctest --test-dir build --output-on-failure
```

If the locally built OpenCV is not found at run time, build with an RPATH that
points at `deps/opencv-install/lib`, or export
`LD_LIBRARY_PATH="$PWD/deps/opencv-install/lib"`.

The build produces two binaries:

- `build/p4-vio` — the session front-end
- `build/p4-calib` — checkerboard camera calibration

## Usage

```bash
# 1. clock alignment and the VIO IMU input (analysis package)
cd analysis
p4slam-pipeline /path/to/session --stop-after clock

# 2. R-VIO2 on that session
../build/p4-vio --vio rvio2 \
    --settings ../config/rvio2-p4slam.yaml \
    --session /path/to/session

# equivalent explicit paths
../build/p4-vio --vio rvio2 \
    --settings ../config/rvio2-p4slam.yaml \
    --session /path/to/session \
    --imu /path/to/session/composer/vio_imu.csv \
    --video /path/to/session/phone/video_1280x720_240.mp4 \
    --out /path/to/session/composer/gt_orientation.csv \
    --video-t0-ns 1700000004500000000
```

Flags:

| Flag | Meaning |
|---|---|
| `--vio rvio2` | Required; R-VIO2 is the only estimator |
| `--settings FILE` | Required OpenCV FileStorage YAML |
| `--session DIR` | Required session root containing `phone/` and `composer/` |
| `--out FILE` | GT CSV path (default `DIR/composer/gt_orientation.csv`) |
| `--video FILE` | Video path (default: the `video_*.mp4` under `DIR/phone`) |
| `--imu FILE` | Clock-mapped IMU input (default `DIR/composer/vio_imu.csv`) |
| `--video-t0-ns NS` | UTC timestamp of video frame zero; default comes from `phone/meta.json` |
| `--help`, `--version` | Usage and version |

The frame anchor is resolved in this order: explicit `--video-t0-ns`, then
`phone/meta.json` field `video_start_utc_ns`, then
`start_boundary_utc_ns`, then the first IMU sample. Frame timestamps come from
the video presentation timestamps relative to that anchor.

## Configuration and calibration

The full capture, fit, repeatability, and plausibility procedure is in
[`../docs/calibration.md`](../docs/calibration.md). This section covers the
settings file and the analysis helpers.

`config/rvio2-p4slam.example.yaml` is the starting point. Copy it to
`config/rvio2-p4slam.yaml` and replace the placeholders:

- `Camera.fx/fy/cx/cy/k1/k2/p1/p2/k3` from `p4-calib` on a checkerboard sweep
  recorded in the same camera mode.
- `Camera.T_BC0`: the camera-to-IMU rigid transform, `[R_ic | t_ic]`, where
  `R_ic` maps camera-frame vectors into the IMU frame and `t_ic` is the camera
  optical centre in the IMU frame, in metres.
- `Camera.T_BC0_GT` and `Camera.nTimeOffset_GT` when the calibration is pinned.

`INI.UseGroundTruthCalib: 1` freezes `q_ci`, `t_ci` and the camera-IMU time
offset at the measured values with a tight prior. With `0`, the filter
estimates them from the seed; the shipped example keeps them frozen.

`analysis` ships two helpers for this:

```bash
# mechanical measurement -> Camera.T_BC0 / T_BC0_GT
p4slam-tbc0-measure --settings config/rvio2-p4slam.yaml \
    --out config/rvio2-p4slam.yaml \
    --cam-x +x --cam-y +y --cam-z +z \
    --imu-in-camera-mm 83,22,27 --use-ground-truth-calib

# refine the seed from a completed run
p4slam-tbc0-iterate --settings config/rvio2-p4slam.yaml \
    --online /path/to/session/composer/t_bc0_online.json \
    --out config/rvio2-p4slam.yaml
```

The camera frame is OpenCV's: `x` right in the image, `y` down, `z` into the
scene. `tbc0-measure` converts a bench reading of "where the IMU sits in camera
coordinates" into `t_ic` for you and rejects a left-handed axis mapping.

`p4-calib` writes a JSON file; `p4slam-compare-calib` checks that independent
sweeps of the same camera mode agree before the values are shipped.

```bash
./build/p4-calib --video /path/to/sweep.mp4 \
    --board 9x6 --square 0.02 --stride 4 --out /path/to/sweep.json
p4slam-compare-calib /path/to/sweep-a.json /path/to/sweep-b.json
```

Pass the measured square edge in metres. `--model`, `--trim`, and
`--max-views` control the fit; run `p4-calib --help` for the full list.

## Outputs

`composer/gt_orientation.csv`:

```
ts_ns,qw,qx,qy,qz,px,py,pz
```

Timestamps are nanoseconds on the common camera timeline. The quaternion is
unit length, scalar first, and world-from-body; it is not conjugated for
output. Position is in metres in the same world frame.

The front-end also writes side-cars under `composer/`:

- `vio_init.json` — the static-initialization window: duration, accumulated
  rotation, mean gyro rate, mean acceleration, and whether the window passed.
- `t_bc0_online.json` — the online camera-IMU estimate at the end of the run:
  `q_ci_xyzw`, `t_ci`, `td_s`, the seed values, the distance from the seed and
  from identity, plausibility warnings, rotation-trust-region clamp counts, and
  non-finite update rejections.

The analysis acceptance gates read these files. A run that never initializes,
initializes from a moving window, or lets the online extrinsic leave the
physical mount envelope is rejected before its GT is used.

## R-VIO2 and licensing

The estimator under `src/rvio2/` is derived from
[R-VIO2](https://github.com/rpng/R-VIO2), pinned at commit
`55770fcaae2763fcba454289c7b966b32b126dd3`. Upstream algorithm files keep
their GPL-3.0-or-later headers. The port layer in this repository removes the
ROS dependency, adds the file front-end, and adds the static-init, calibration
prior, update trust-region, and frame-anchor behavior.

Because `p4-vio` links R-VIO2, the repository as a whole is
GPL-3.0-or-later. See `THIRD_PARTY_NOTICES.md` at the repository root and
`third_party/rvio2/LICENSE`.

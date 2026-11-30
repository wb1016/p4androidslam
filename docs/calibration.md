# Calibration

Three independent calibrations make a session usable:

1. camera intrinsics for the exact capture mode;
2. the camera-to-IMU transform `Camera.T_BC0`;
3. the IMU zero-rate offset stored in the recorder.

Each has its own failure mode, and each is checked before a trajectory is
accepted.

## Camera intrinsics

### Pattern

Generate the default board with:

```bash
python3 tools/make_checkerboard.py --out checkerboard_9x6.png
```

The pattern is ten by seven squares, giving nine by six inner corners. Print it
flat, measure the square edge in metres, and use that number as `--square`.
The printed size is what the calibration believes; an unmeasured rescale
produces a plausible but wrong focal length.

### Sweep

Record the board with the same phone, lens, resolution, and frame rate used for
real sessions. Cover the frame:

- tilt the board around both image axes, not just in plane;
- vary distance so the board occupies different fractions of the frame;
- keep the whole board visible and sharp;
- avoid motion blur and screen flicker;
- include at least twenty distinct views, more if the scene is noisy.

The tool samples every Nth frame (`--stride`, default 4) and keeps frames where
all corners are found. At least ten complete views are required.

### Fit

```bash
./composer/build/p4-calib --video sweep.mp4 \
    --board 9x6 --square 0.02 --stride 4 \
    --out sweep.json
```

Options:

| Option | Meaning |
|---|---|
| `--board WxH` | Inner-corner count; default `9x6` |
| `--square M` | Square edge in metres |
| `--stride N` | Decode every Nth frame |
| `--max-views N` | Uniformly keep at most N views; 0 keeps all |
| `--trim PX` | Drop views above this mean reprojection error and refit |
| `--model full\|k1k2p12\|k1k2` | Distortion model |
| `--out FILE` | JSON output |

The tool rejects a fit when:

- fx and fy differ by more than 5%;
- the principal point is more than 10% of the image size from the centre;
- radial distortion is outside `|k| <= 1`, tangential outside `|p| <= 0.1`;
- focal length is outside 400-3000 px;
- the 95th percentile reprojection error exceeds 2 px;
- the board tilt range is under 20°.

A rejected fit is a capture problem, not a threshold to relax. The most common
cause is a sweep that never tilted enough, which leaves the focal length weakly
constrained.

### Repeatability

Run at least two independent sweeps and compare them:

```bash
p4slam-compare-calib sweep-a.json sweep-b.json
```

The comparison checks the spread of fx/fy, the principal point, and the corner
radial correction. A single low residual does not prove correctness: a wrong
object grid or a small tilt range can fit its own subset smoothly.
Repeatability across captures is the invariant to trust.

Write the accepted values into `composer/config/rvio2-p4slam.yaml`:

```
Camera.fx, Camera.fy, Camera.cx, Camera.cy
Camera.k1, Camera.k2, Camera.k3, Camera.p1, Camera.p2
Camera.width, Camera.height, Camera.fps
```

The shipped `.example.yaml` contains placeholders. A pipeline run with it is a
smoke test, not calibrated data.

## Camera-to-IMU transform

`Camera.T_BC0` is a 4x4 matrix `[R_ic | t_ic]`:

- `R_ic` maps camera-frame vectors into IMU coordinates;
- `t_ic` is the camera optical centre in the IMU frame, in metres;
- the camera frame is OpenCV's `x` right, `y` down, `z` into the scene.

### Mechanical seed

`p4slam-tbc0-measure` converts a bench measurement into the settings file:

```bash
p4slam-tbc0-measure --settings composer/config/rvio2-p4slam.yaml \
    --out composer/config/rvio2-p4slam.yaml \
    --cam-x +x --cam-y +y --cam-z +z \
    --imu-in-camera-mm 83,22,27 \
    --use-ground-truth-calib
```

`--cam-x`, `--cam-y`, and `--cam-z` describe how the camera axes are oriented
in IMU coordinates using signed IMU axis names. `--imu-in-camera-mm` is where
the IMU sits in camera coordinates. The tool rejects a left-handed mapping. It
writes both `Camera.T_BC0` and `Camera.T_BC0_GT`.

### Refinement

If the seed is approximate, run the estimator once with the calibration
unfrozen and use either side-car:

```bash
p4slam-tbc0-iterate --settings composer/config/rvio2-p4slam.yaml \
    --online /path/to/session/composer/t_bc0_online.json \
    --out composer/config/rvio2-p4slam.yaml
```

or the hand-eye result:

```bash
p4slam-tbc0-iterate --settings composer/config/rvio2-p4slam.yaml \
    --refine /path/to/session/composer/t_bc0_refine.json \
    --rotate-by-refine \
    --out composer/config/rvio2-p4slam.yaml
```

`--rotate-by-refine` is required with `--refine`; it applies the hand-eye
deviation to the orientation seed. Freeze the calibration again once the
estimate is stable:

```
INI.FreezeCalib: 1
INI.UseGroundTruthCalib: 1
```

With the freeze on, the filter holds `q_ci`, `t_ci`, and the camera-IMU time
offset at the seed with a tight absolute prior. With it off, the filter
estimates them from the seed and can drift into a wrong solution.

### Plausibility

The acceptance gate rejects a run when:

- `|t_ci|` exceeds 0.2 m;
- `|td|` exceeds 20 ms;
- the online rotation moved more than 45° from the seed.

A large stable rotation away from the seed usually means the seed orientation is
wrong. Tightening the gate is not the fix; remeasure the mount or refine the
seed.

## IMU zero-rate offset

The recorder estimates gyro bias and the accelerometer offset that makes
gravity one g. It runs at boot and can be repeated from the console:

```
p4> calibrate
```

The device must be still:

- up to six settle checks at 500 ms intervals; two consecutive still checks
  are enough to proceed;
- a 500 ms pause;
- a 3 s acquisition window;
- motion, a missing gravity axis, a sample timeout, or an implausible result
  aborts the attempt.

A valid bias is stored in NVS under the sensor name. A failed fresh attempt
restores the stored bias only if it is still plausible. The applied bias is
subtracted from every raw record and listed in `p4/meta.json`. An uncalibrated
session is flagged by QA; the numbers still exist, but bias-sensitive metrics
include the zero-rate offset.

## Acceptance

Calibration is not done when the numbers are written. A take is accepted only
when the pipeline gates pass:

- video texture and integrity;
- static initialization from a still window;
- online extrinsic inside the mount envelope;
- GT gravity floor on still segments, or GT-versus-VQF gravity agreement when
  no still segment exists;
- GT continuity.

See [`pipeline.md`](pipeline.md) for the thresholds and the meaning of each
failure.

## Practical order

1. Generate and print the checkerboard.
2. Record several sweeps in the final camera mode.
3. Fit with `p4-calib`; reject weak or implausible fits.
4. Compare independent sweeps with `p4slam-compare-calib`.
5. Measure the mount with `p4slam-tbc0-measure`, or refine an existing seed.
6. Freeze the calibration in the settings file.
7. Hold the rig still at the start of each take for static initialization.
8. Read `acceptance.json` before using a GT.

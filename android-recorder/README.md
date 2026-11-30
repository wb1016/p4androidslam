# Android recorder

Phone-side capture for a P4 SLAM session. The app records a 240 fps H.264/MP4
video and a raw inertial CSV while it conducts a two-tone acoustic handshake
with the ESP32-P4 recorder. Everything else — visual-inertial odometry, ground
truth, alignment — runs offline in `composer/`.

The phone is a recorder, not a compute node. Its inertial log is used to bridge
clock domains and to timestamp video; the P4 IMU is the ground-truth sensor.
The app does not run visual-inertial odometry.

## Requirements

- Android 13 (API 33) or newer.
- A back camera that advertises Camera2 constrained high-speed video and a
  240 fps mode at 1280x720 (preferred), 1920x1080, or 640x480.
- Gyroscope and accelerometer exposed through `SensorManager`.
- A microphone that can capture 48 kHz mono.
- Optional: GPS fix for the `ts_gps_ns` column, network access for NTP.

A device that cannot provide both 240 fps video and a back-camera high-speed
session will not record: the camera is mandatory so that a take always has a
video track.

## Camera selection

The app probes the back camera's high-speed sizes in this order:

1. 1280x720
2. 1920x1080
3. 640x480

A fixed `[240, 240]` frame-rate range is preferred. If no fixed range exists,
the first range whose upper bound reaches 240 fps is accepted and its bounds
are recorded in `phone/meta.json` as `camera_config`. A non-fixed range can drop
below 240 fps mid-take, which breaks a constant frame grid and is visible to the
analysis.

The viewfinder is stream 0 and the recorder is stream 1. This order follows the
camera HAL's expectation for a preview-led pipeline. A HAL that rate-decimates
a single stream index then decimates the preview instead of the recorded
stream. Some devices reject a preview-plus-recording high-speed session; the
app retries with the recorder stream alone, keeps recording, and stores
`preview: "unsupported"`.

Electronic and optical stabilization are requested off when the device exposes
explicit off modes. The resulting state is written as a human-readable string
in `stabilization`. Video is encoded as H.264 in MP4 at roughly 50 Mbit/s.

The activity is locked to landscape. The MP4 orientation hint is zero, so the
viewfinder shows the encoder's frame; rotating the phone during a take rotates
the scene, not the container.

## Build and install

Use JDK 17 and Android SDK platform 34. Create an untracked `local.properties`
in this directory pointing at the SDK:

```properties
sdk.dir=/path/to/android-sdk
```

Then:

```bash
./gradlew :app:testDebugUnitTest
./gradlew :app:assembleDebug
adb install -r app/build/outputs/apk/debug/app-debug.apk
```

The Gradle wrapper is pinned to a version compatible with the Android Gradle
plugin in `build.gradle.kts`. The application ID and Kotlin package are
`space.cobaltworks.p4slam`.

## Permissions

The first launch requests camera, microphone, location (the coarse and fine
pair that Android requires together), and high-sampling-rate sensor access.
All are needed for a complete session: camera for video, microphone for the
acoustic link, location for the GPS time column, and the high-rate sensor
permission for full-rate inertial samples. Denying a permission leaves the app
unable to start a take.

`INTERNET` and `ACCESS_NETWORK_STATE` are normal permissions used by the SNTP
query.

## Recording workflow

1. Start the P4 recorder and wait for its two ready beeps.
2. Hold the phone in landscape. The activity is locked to that orientation
   because the MP4 orientation hint is zero; the viewfinder shows what the
   encoder receives.
3. Press *Start*. The app allocates a new session directory, queries NTP
   (best effort), verifies that the inertial sensors exist, opens the camera,
   and starts the microphone capture. A camera or sensor failure aborts before
   any acoustic exchange.
4. The app sends Start attempt 1 (`S`), then 2 (`U`), then 3 (`O`) until the P4
   echoes one. The echoed attempt names the emission both recorders anchor on.
5. Each side waits for the first 500 ms boundary at or after the request onset
   plus a four-second guard. The phone computes it on its UTC base; the P4 uses
   its own base, which is UTC only after SNTP. The acoustic timestamps and the
   offline gyro fit recover the residual.
6. Move the rig through the planned excitation while the board stays in frame.
7. Press *Stop*. The app sends End attempts (`E`, `N`, `G`), stops video and
   the IMU log, and writes `phone/meta.json`.

If no Start echo arrives after three attempts, the take is aborted and the app
still sends End so a P4 that heard an earlier attempt stops. The abort reason is
stored in the metadata; no phone-only take is kept as a dataset session.

The acknowledgement path rejects an echo that names an attempt the app never
sent or that arrives before that request's message could have finished. Those
checks keep a corrupted or stale echo from anchoring the two recorders one
attempt apart.

## Output

A start creates a fresh directory, named from the UTC date and a persistent
counter:

```
{YYYYMMDD}_run{NNN}/
-   phone/
-   -   imu_raw.csv
-   -   meta.json
-   -   video_1280x720_240.mp4
```

`video_*` encodes the resolved capture size. The IMU CSV has nine columns:

```
ts_ntp_ns,ts_mono_ns,ts_gps_ns,gx_dps,gy_dps,gz_dps,ax_g,ay_g,az_g
```

Gyro and accelerometer rows are separate; the opposite value columns are empty.
The full field contract, including every `meta.json` key, is in
[`../docs/dataset-format.md`](../docs/dataset-format.md).

### Metadata

`phone/meta.json` is the complete session provenance. It contains the format
tag, handshake and NTP status, camera configuration, stabilization and preview
state, every start/stop emission and acknowledgement time, the planned
boundary and its lateness, video and IMU start/end times (UTC, with monotonic
twins where recorded), row counts, I/O errors, NTP offset and round-trip time,
abort reason, and acoustic decoder counters. Fields that did not occur are
zero; timestamps are integer nanoseconds.

The directory is created under the app-specific external files directory, so it
can be pulled without broad storage permission:

```bash
adb pull /sdcard/Android/data/space.cobaltworks.p4slam/files/<session>/
```

## Timing sources

- Monotonic: `elapsedRealtimeNanos` from the sensor events and camera
  callback. It never steps and is the source of truth for phone sensor timing.
- UTC: the app pins one monotonic-to-UTC pair at session start from the
  system UTC time plus the NTP offset. Every CSV timestamp is derived from that
  pinned pair, so a wall-clock correction during the take does not step the
  log. If the NTP query fails, the session continues with `ntp_ok: false` on
  the pinned system base.
- GPS: the time of the latest fix, repeated until a newer one arrives. It is
  diagnostic and optional.

The acoustic request and acknowledgement times are stored in both UTC and
monotonic form so the analysis can use either base without recomputing the
pinned offset.

## Failure behaviour

| Condition | Result |
|---|---|
| Runtime permission denied | No take starts |
| No usable high-speed camera mode | No take starts |
| Sensor missing | Take aborts before the acoustic exchange |
| Preview plus recording rejected | Retry with recorder stream only; `preview: "unsupported"` |
| No Start echo after three attempts | Abort, send Stop, store the reason |
| Echo names an unsent or impossible attempt | Ignore it and continue retrying |
| NTP query fails | Continue; `ntp_ok: false` |
| IMU log write fails | Row error counter increases; the take still stops cleanly |

## Known limits

- Camera support is the hard gate. Some devices expose high-speed video only
  at 1080p or only with a non-fixed frame-rate range. The app records such a
  device but reports the resolved range; a non-fixed range can drop below
  240 fps mid-take and breaks a constant frame grid.
- Preview fallback. If the camera rejects a preview-plus-recording session,
  the app retries with the recorder stream alone. Video is still produced and
  `meta.json` says `preview: "unsupported"`.
- Stabilization. EIS and OIS are requested off when the device supports an
  explicit off mode. Combined EIS/OIS states are written to the metadata.
- NTP is best effort. A failed query does not abort a take. Timestamps stay
  on the pinned monotonic base and the session is flagged with `ntp_ok: false`.
- No thermal manager. The screen is kept awake while the app runs, but the
  app does not segment long takes or stop on thermal warnings.
- No frame-level synchronization. Video start (UTC and monotonic) and end
  (UTC) times are recorded; per-frame correlation is refined offline by the
  composer.
- Latency constants are nominal. The acoustic TX and RX path latencies are
  fixed defaults shared with the firmware. They are adequate for boundary
  selection but are not a substitute for an audio-loopback calibration.

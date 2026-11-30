# Dataset format

This document defines the on-disk contract shared by the firmware recorder,
the Android recorder, the composer front-end, and the analysis pipeline. The
binary layouts and field names are compatibility commitments: tools written
against this document rely on these layouts and units.

## Session directory

A complete session is one directory:

```
{date}_{run}_{imu}/
-   phone/
-   -   video_<width>x<height>_<fps>.mp4
-   -   imu_raw.csv
-   -   meta.json
-   p4/
-   -   imu_raw.bin
-   -   vqf_fused.bin
-   -   meta.json
-   composer/
-   -   gt_orientation.csv
-   -   ...derived artifacts...
-   merge.json            optional, present after device directories are paired
```

- `{date}` is `YYYYMMDD` when the recorder had a valid UTC date, otherwise
  `undated`.
- `{run}` is the literal `run` followed by at least three decimal digits
  (`run` plus `NNN`). Each recorder persists its counter and formats it with at
  least three digits.
- `{imu}` is the detected inertial sensor name, with spaces replaced by `-`.

The device recorders create their halves independently. `phone/` is written by
the Android application. The ESP32-P4 firmware writes the recorder half on its
card, and the pairing step places it under `p4/`. The composer only writes
under `composer/`. A pairing step may hardlink, symlink, or copy the two device
halves into the layout above and records what it did in `merge.json`.

All timestamps are integer nanoseconds. They are signed 64-bit values and must
not be routed through floating point before storage.

## `merge.json`

`p4slam-merge` writes a manifest at the session root after it links the two
device halves. It is not written by either recorder.

| Field | Type | Meaning |
|---|---|---|
| `format` | string | `p4slam-merged-session-v1` |
| `name` | string | Derived session directory name |
| `created_utc_ns` | int | Manifest creation time, UTC |
| `phone_source` | string | Original phone session path |
| `p4_source` | string | Original recorder session path |
| `phone_dir` | string | Resolved phone half |
| `p4_dir` | string | Resolved recorder half |
| `imu` | string or null | IMU name from `p4/meta.json` |
| `clock_source` | string or null | Recorder clock source |
| `fw_version` | string or null | Recorder firmware version |
| `video` | string or null | Linked video file name |
| `mode` | string | Requested `hardlink`, `symlink`, or `copy` |
| `correlation` | number or null | Gyro correlation supplied by `p4slam-pair` |
| `rigid` | bool or null | Whether the pair cleared the rigid-mount threshold |
| `warnings` | array | Pairing or missing-file warnings |
| `files` | array | One entry per linked file: `path`, `source`, `bytes`, `link` |

`link` records the mechanism that actually succeeded, which can differ from
`mode` when a hardlink falls back to a symlink or copy.

## `phone/imu_raw.csv`

The phone log is a header row followed by one row per sensor event:

```
ts_ntp_ns,ts_mono_ns,ts_gps_ns,gx_dps,gy_dps,gz_dps,ax_g,ay_g,az_g
```

| Column | Unit | Meaning |
|---|---|---|
| `ts_ntp_ns` | ns | Event time on the session's pinned UTC base |
| `ts_mono_ns` | ns | `elapsedRealtimeNanos` of the sensor event |
| `ts_gps_ns` | ns | Time of the most recent GPS fix, or `0` |
| `gx_dps`,`gy_dps`,`gz_dps` | deg/s | Gyroscope, body axes |
| `ax_g`,`ay_g`,`az_g` | g | Accelerometer, body axes |

Rules:

- Android delivers gyroscope and accelerometer as separate streams. A gyro row
  fills the three gyro columns and leaves the three accel columns empty; an
  accel row does the opposite. Consumers must treat empty cells as "not part
  of this row" rather than zero.
- Android reports rad/s and m/s²; the file stores deg/s and g.
- `ts_mono_ns` is the monotonic source of truth. `ts_ntp_ns` is derived through
  the session's pinned UTC-to-monotonic mapping, so it does not step when the
  wall clock is corrected mid-session. A log from another client, or an
  inconsistent file, can still contain a step; the composer repairs it from
  the monotonic column.
- Rows are written oldest-first inside a short reorder window, but Android can
  still deliver a late event. Consumers must sort by `ts_mono_ns` before
  interpolation.
- A GPS fix timestamp is repeated on every row until a newer fix arrives.

## `phone/meta.json`

The phone metadata is a JSON object. Required fields:

| Field | Type | Meaning |
|---|---|---|
| `format` | string | `phone-session-v0` |
| `device` | string | `phone` |
| `handshake_ok` | bool | Start exchange with the P4 completed |
| `ntp_ok` | bool | NTP offset was valid for this session |
| `camera_config` | string | Selected high-speed camera configuration |
| `stabilization` | string | EIS/OIS state description |
| `preview` | string | Preview state, or `unsupported` |
| `s_attempts` | int | Start requests sent |
| `s_emit_utc_ns` | int | UTC time the successful Start request was emitted |
| `s_emit_mono_ns` | int | Monotonic equivalent of `s_emit_utc_ns` |
| `s_ack_recv_utc_ns` | int | UTC time the Start acknowledgement was received |
| `s_ack_recv_mono_ns` | int | Monotonic equivalent of the Start acknowledgement |
| `start_boundary_utc_ns` | int | Planned start boundary, UTC |
| `start_boundary_mono_ns` | int | Planned start boundary, monotonic |
| `start_boundary_lateness_ms` | int | Lateness of the start relative to the boundary |
| `e_attempts` | int | Stop requests sent |
| `e_emit_utc_ns` | int | UTC time of the successful Stop request |
| `e_emit_mono_ns` | int | Monotonic equivalent of the Stop request |
| `e_ack_recv_utc_ns` | int | UTC time of the Stop acknowledgement |
| `e_ack_recv_mono_ns` | int | Monotonic equivalent of the Stop acknowledgement |
| `video_start_utc_ns` | int | Video recording start timestamp, UTC |
| `video_start_mono_ns` | int | Video recording start timestamp, monotonic |
| `video_end_utc_ns` | int | Video recording stop timestamp, UTC |
| `imu_start_utc_ns` | int | Phone IMU logging start, UTC |
| `imu_start_mono_ns` | int | Phone IMU logging start, monotonic |
| `imu_end_utc_ns` | int | Phone IMU logging end, UTC |
| `imu_gyro_rows` | int | Gyro rows written |
| `imu_accel_rows` | int | Accel rows written |
| `imu_io_errors` | int | Failed writes while logging |
| `ntp_offset_ms` | number | NTP offset added to the pinned UTC base |
| `ntp_rtt_ms` | number | NTP round-trip time |
| `s_ack_attempt` | int | Start request that produced the acknowledgement |
| `e_ack_attempt` | int | Stop request that produced the acknowledgement |
| `abort_reason` | string or null | Why the session aborted early, if it did |
| `morse_rx` | object | Acoustic decoder counters, see below |
| `audio_effects` | string | Audio effects state summary |

Sync event fields use `0` when the event did not occur. UTC fields and their
monotonic twins share the session's pinned UTC-to-monotonic mapping.

`morse_rx` contains `blocks`, `blocks_muted`, `elements`, `letters`,
`messages`, `edges`, `peak_amp`, plus abort counters `abort_votes`,
`abort_noise`, `abort_symbols`, `abort_letter`, `abort_unconfirmed`, and
`abort_mismatch`.

## `p4/imu_raw.bin`

The raw IMU log is a packed, little-endian binary file:

```
FileHeader (92 bytes)
RawRecord[record_count] (44 bytes each)
FileFooter (16 bytes)
```

### FileHeader

| Offset | Size | Field | Type | Meaning |
|---:|---:|---|---|---|
| 0 | 8 | `magic` | char[8] | `P4RAW001` or `P4VQF001` |
| 8 | 4 | `header_size` | uint32 | Always 92 |
| 12 | 4 | `record_size` | uint32 | 44 for raw, 32 for fused |
| 16 | 2 | `format_version` | uint16 | 1 |
| 18 | 2 | `reserved0` | uint16 | 0 |
| 20 | 8 | `start_ns` | int64 | Session start on the `time_base` timeline |
| 28 | 8 | `boundary_ns` | int64 | Planned session start boundary on the `time_base` timeline |
| 36 | 4 | `odr_hz` | uint32 | Nominal output rate |
| 40 | 1 | `time_base` | uint8 | 0 = monotonic since boot, 1 = UTC epoch |
| 41 | 3 | `reserved1` | uint8[3] | 0 |
| 44 | 16 | `imu_name` | char[16] | NUL-padded sensor name |
| 60 | 16 | `clock_source` | char[16] | NUL-padded clock source |
| 76 | 16 | `fw_version` | char[16] | NUL-padded firmware version |

### RawRecord

| Offset | Size | Field | Type | Meaning |
|---:|---:|---|---|---|
| 0 | 4 | `seq` | uint32 | Zero-based, monotonically increasing |
| 4 | 8 | `ts_ns` | int64 | Sample timestamp on the `time_base` timeline |
| 12 | 12 | `gyro_dps` | float32[3] | Bias-corrected angular rate, deg/s |
| 24 | 12 | `accel_g` | float32[3] | Specific force, g |
| 36 | 4 | `temp_c` | float32 | Sensor temperature, °C |
| 40 | 1 | `flags` | uint8 | Sample flags |
| 41 | 3 | `reserved` | uint8[3] | 0 |

The current sensor flags use bit 0 for a timestamp-grid re-anchor; bits 1-7 are
reserved. Consumers must ignore unknown bits.

### FileFooter

| Offset | Size | Field | Type | Meaning |
|---:|---:|---|---|---|
| 0 | 8 | `magic` | char[8] | `P4END001` |
| 8 | 8 | `record_count` | uint64 | Number of records written |

### Sequence and finalization rules

- `seq` starts at 0 for each file and increases by one per record. A gap means
  data loss.
- The footer exists only after a clean finalization. Its `record_count` is the
  authoritative count for a finalized file.
- Records begin after `header_size` bytes. Readers must use `header_size` and
  `record_size` from the header, not hard-coded offsets, after validating them.
- A reader that finds no footer, a short footer, a sequence break, or a footer
  count larger than the sequence-continuous prefix treats the file as crashed:
  it keeps the longest complete, sequence-continuous prefix and discards the
  damaged tail. Recovery must preserve any valid footer when the body is
  truncated.

## `p4/vqf_fused.bin`

Same header and footer as the raw log, with `magic = P4VQF001` and 32-byte
records:

| Offset | Size | Field | Type | Meaning |
|---:|---:|---|---|---|
| 0 | 4 | `seq` | uint32 | Zero-based, monotonically increasing |
| 4 | 8 | `ts_ns` | int64 | Timestamp shared with the raw stream |
| 12 | 16 | `quat` | float32[4] | Orientation, scalar first: `w, x, y, z` |
| 28 | 1 | `flags` | uint8 | Fusion flags |
| 29 | 3 | `reserved` | uint8[3] | 0 |

`quat` is the 6-axis orientation reported by the filter. It is scalar-first
(`w` first), unit length, and uses the same body convention as the raw gyro and
accel axes. Consumers must normalize or validate it before use.

## `p4/meta.json`

The P4 metadata is a JSON object written at finalization. Required fields:

| Field | Type | Meaning |
|---|---|---|
| `format` | string | `imu_raw.bin-v1` |
| `fused_format` | string | `vqf_fused.bin-v1` |
| `fw_version` | string | Firmware version string |
| `imu` | string | Detected IMU name |
| `clock_source` | string | Clock source description |
| `sd` | object | SD provenance, see below |
| `calibration` | object | Calibration in force, see below |
| `odr_hz` | int | Nominal output rate |
| `measured_rate_hz` | number | Rate implied by the measured sample period |
| `rate_source` | string | Description of the applied sample-period source |
| `sample_period_ns` | int | Period actually applied to the timestamp grid |
| `measured_period_ns` | int | Raw measured period, or `0` |
| `grid_span_ns` | int | Last sample time minus first sample time |
| `time_base` | string | `monotonic` or `utc` |
| `ntp` | object | NTP status and provenance |
| `start_boundary_ns` | int | Planned shared start boundary |
| `s_onset_ns` | int | Decoded Start onset on the P4 clock |
| `s_ack_emit_ns` | int | Start acknowledgement emission |
| `e_onset_ns` | int | Decoded Stop onset, or `0` when the safety cap ended it |
| `e_ack_emit_ns` | int | Stop acknowledgement emission |
| `raw_records` | int | Raw records written |
| `fused_records` | int | Fused records written |
| `queue_dropped` | int | Samples dropped because the in-memory queue was full |
| `fifo_overflows` | int | Sensor FIFO overflow events reported by the driver |
| `grid_backward_clamped` | int | Re-anchors clamped to keep time monotonic |
| `write_failed` | bool | A write failure latched during the session |
| `write_errors` | int | Count of failing write calls |
| `max_sync_ms` | number | Worst flush-and-sync duration |
| `morse_rx` | object | Acoustic decoder counters |
| `finalized` | bool | Metadata was written at finalization; inspect `write_failed` for log health |

`sd` contains `slot` (`0`, `1`, or `-1` if unmounted), `bus` (`iomux` or
`matrix`), `width`, `freq_khz`, `mount_attempt`, `card`, `serial`, and
`capacity_bytes`.

`calibration` contains `status`, `applied`, `accel_bias_g` (3 numbers), and
`gyro_bias_dps` (3 numbers). The bias is already removed from the records in
`imu_raw.bin`; the object records what was subtracted.

`ntp` contains `state`, `detail`, `enabled`, `wifi_connected`, `synced`,
`utc_valid`, `ssid`, `ip`, `server`, `offset_ns`, `rtt_ns`, `samples`,
`attempts`, `failures`, and `last_sync_utc_ns`. Empty or unknown provenance
strings are allowed; they are escaped so the document is always valid JSON.

`morse_rx` contains `blocks`, `blocks_muted`, `elements`, `letters`,
`messages`, `edges`, `peak_amp`, and an `abort` object with `votes`, `noise`,
`symbols`, `letter`, `unconfirmed`, and `mismatch`.

## `composer/gt_orientation.csv`

Ground-truth orientation and position produced by the visual-inertial
front-end:

```
ts_ns,qw,qx,qy,qz,px,py,pz
```

| Column | Unit | Meaning |
|---|---|---|
| `ts_ns` | ns | Common camera timeline |
| `qw`,`qx`,`qy`,`qz` | unit quaternion | World-from-body orientation, scalar first |
| `px`,`py`,`pz` | m | Body position in the world frame |

The quaternion is world-from-body (also called world-from-IMU when the body
frame is the IMU frame). It is not conjugated for output. Positions are in the
same world frame and metric scale defined by the calibration.

## `composer/vio_imu.csv`

The clock-mapped P4 inertial stream consumed by `p4-vio`. It uses the same
nine-column layout as `phone/imu_raw.csv`:

```
ts_ntp_ns,ts_mono_ns,ts_gps_ns,gx_dps,gy_dps,gz_dps,ax_g,ay_g,az_g
```

| Column | Unit | Meaning |
|---|---|---|
| `ts_ntp_ns` | ns | P4 sample time mapped onto the camera timeline |
| `ts_mono_ns` | ns | Original P4-domain stamp, kept as provenance |
| `ts_gps_ns` | ns | Always `0`; the P4 has no GPS receiver |
| `gx_dps`,`gy_dps`,`gz_dps` | deg/s | Bias-corrected P4 gyro |
| `ax_g`,`ay_g`,`az_g` | g | P4 specific force |

Every row carries all six inertial values; unlike the phone log, empty cells
are not expected. Consumers must not treat this file as phone IMU data.

## `composer/dataset-NNNN.npz`

Dataset shards are written on the P4 1.6 kHz timestamp grid. Every shard has
the same leading length and these arrays:

| Key | Shape | Meaning |
|---|---|---|
| `ts_ns` | `(N,)` | P4-grid timestamp |
| `gyro` | `(N, 3)` | P4 gyro, deg/s |
| `accel` | `(N, 3)` | P4 specific force, g |
| `gt_quat` | `(N, 4)` | GT orientation, scalar first, world-from-body |
| `vqf_quat` | `(N, 4)` | On-board VQF orientation, scalar first |
| `valid` | `(N,)` | False where a stream was interpolated across a dropout |

Rows with `valid = 0` are present for alignment but must be excluded from
benchmark statistics and downstream use. The pipeline writes NPZ shards; the
export module can also write HDF5 when `h5py` is installed.

## Compatibility contract

- The binary header carries `format_version = 1`. A different record layout,
  units, byte order, or field meaning is a different version; readers reject
  unknown versions instead of guessing.
- The magic strings identify the file kind independently of the extension.
- JSON metadata may carry extra fields: consumers ignore unknown fields, while
  the required fields listed here keep their meaning.
- Unknown sample or fusion flag bits are ignored.
- The phone CSV header is part of the contract: the nine columns above stay in
  order.
- Empty fields are data, not errors. A consumer that cannot represent them
  must mask those rows rather than substitute zero.

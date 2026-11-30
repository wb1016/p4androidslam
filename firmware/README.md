# Firmware

ESP-IDF firmware for the ESP32-P4 session recorder. It samples the IMU over
SPI, writes the raw and fused binary streams to microSD, runs the VQF
orientation filter on-device, and controls the session through a two-tone Morse
link with the phone. An optional profile adds a one-shot SNTP exchange through
the ESP32-C6.

The implementation lives in `main/`; the pure-logic host tests are in `test/`.
The on-disk structures and metadata fields are specified in
[`../docs/dataset-format.md`](../docs/dataset-format.md). The P4 pin map and
board errata are in [`../docs/hardware.md`](../docs/hardware.md); the custom
carrier and IMU module are in [`../hardware/README.md`](../hardware/README.md).

## Hardware requirements

- Waveshare ESP32-P4-WIFI6 development board with ESP32-P4 silicon v3.2.
- ICM-45686 module (primary; the custom icm-module).
- LSM6DSV module (experimental; a separately sourced module with the same
  BMI160-style breakout footprint, not the custom icm-module).
- microSD card, preferably exFAT for large cards.
- Optional ESP32-C6 module with ESP-Hosted firmware for the SNTP profile.
- CH343 USB-UART connection for flashing and the `p4>` console.

The complete pin map and board errata are in `../docs/hardware.md`. Important
constraints:

- The microSD rail is enabled by driving GPIO45 low.
- The SD I/O LDO channel 4 must be acquired before mounting.
- The SD link defaults to 4 MHz. Higher clocks have produced card-independent
  write stalls on this board.
- GPIO27 must remain an input until the IMU has been identified.

## ESP-IDF and components

The firmware targets ESP-IDF v6.1 or newer and builds as an ESP-IDF project.
Component Manager resolves `espressif/esp_codec_dev` and
`espressif/esp_hosted` from `main/idf_component.yml`.

VQF 2.1.2 is vendored under `components/vqf/` with its MIT license. The
timestamped adapter in `components/vqf_adapter/` is original code.

### Optional ESP-IDF patch

If an exFAT card reports `FR_NO_FILESYSTEM`, apply the FatFs patch:

```bash
git -C "$IDF_PATH" apply \
  "$PWD/patches/ffconf-exfat.patch"
```

Do this only when needed; see `patches/README.md`.

### ESP32-C6 co-processor

The SNTP profile needs an ESP32-C6 running matching ESP-Hosted firmware, with
the SDIO transport enabled. Flash the co-processor through header4 pins 3/4
(C6 UART0). The host and co-processor must use the same ESP-Hosted revision.
The C6 radio is 2.4 GHz only.

## Build and flash

Default SD-only profile:

```bash
. "$IDF_PATH/export.sh"
cd firmware
idf.py set-target esp32p4
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

Optional SNTP profile:

```bash
idf.py -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.sntp.defaults" \
       set-target esp32p4
idf.py -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.sntp.defaults" \
       build
```

Then configure the access point and SNTP settings:

```bash
idf.py menuconfig
# P4 IMU recorder -> Wi-Fi / SNTP
```

Set `RECORDER_WIFI_SSID`, `RECORDER_WIFI_PASSWORD`, and optionally the servers.
An empty SSID disables the attempt at runtime.

## Boot sequence

1. Initialize NVS. A full or incompatible partition is erased and retried.
2. Initialize the ES8311 codec and I2S. If audio fails, the firmware continues
   for diagnostics but cannot run a session.
3. Emit the boot-start beep: 1000 Hz for 150 ms.
4. Initialize SPI2, release GPIO27 to high impedance, and probe WHO_AM_I.
5. Mount the microSD card. A mount failure ends the boot after the diagnostic.
6. Start the detected IMU at a requested 1600 Hz.
7. Allocate the sample queue, trying 1024, 512, and 256 entries in order.
8. Run zero-rate offset calibration. A fresh result is stored in NVS only when
   it passes the gates; otherwise the previous bias is restored when it is
   still plausible.
9. Measure the actual sample period in two 400 ms windows and choose the
   timestamp-grid period.
10. In the SNTP profile, attempt one UTC synchronization unless the card
    occupies SDMMC slot 1.
11. Start the console, emit two 2000 Hz ready beeps separated by 100 ms, and
    wait for the phone's start request.

If no IMU is detected, the board still mounts the card and prints diagnostics,
then stops. Audio is required for a session; without it the board never reaches
the ready state.

## Session state machine

```mermaid
stateDiagram-v2
    [*] --> Boot
    Boot --> Detect: NVS, audio, SPI
    Detect --> Mount
    Mount --> Halt: card mount failed
    Mount --> StartImu: card mounted
    StartImu --> Halt: no IMU detected
    StartImu --> Calibrate
    Calibrate --> MeasureRate
    MeasureRate --> Ready
    Ready --> WaitBoundary: Start letter decoded
    WaitBoundary --> Record: 500 ms boundary
    Record --> Finalize: Stop, write failure, stall, or 30 min cap
    Finalize --> Drain: footers and metadata
    Drain --> [*]: reset
```

### Waiting for start

The audio decoder listens continuously. The first Start letter that passes the
two-copy vote becomes the anchor. Each side chooses the first 500 ms boundary
at or after

```
anchor_onset + 4 s
```

on its own clock. The four-second guard leaves time for the acknowledgement and
for both recorders to enter their logging loops. When the P4 has a valid SNTP
base the boundary is a UTC boundary; otherwise it is a boundary on the
monotonic base, and the analysis recovers the residual offset from the boundary
difference, the acoustic ties, and the gyro fit.

The board echoes the anchored attempt letter only if the acknowledgement can
still be emitted at least 1.2 s before the boundary. If it cannot, the request
is ignored and the phone retries.

A Stop letter received while waiting cancels a pending start and is echoed. A
Stop received after the session has started ends it.

### Recording

At the boundary the firmware flushes stale FIFO samples, creates the session
directory, writes both headers, resets the timestamp grid, and starts two
tasks:

| Task | Priority | Work |
|---|---:|---|
| `imu` | 20 | Drain the sensor FIFO in batches of 32, apply the bias, enqueue samples |
| `logger` | 5 | Pop samples, run VQF, write raw and fused records, sync every 2 s |

The queue is allocated during boot; if the full depth cannot be created the
firmware falls back to 512 or 256 entries. Queue drops, FIFO overflow events,
and grid clamps are counted and stored in `p4/meta.json`.

A session ends on any of:

- a validated Stop letter;
- a latched SD write failure (three low beeps are emitted);
- no logger heartbeat for 10 s;
- the 30-minute safety cap.

After the tasks drain, the firmware writes the footer and metadata, waits four
seconds for a repeated Stop request, dumps decoder statistics, prints a final
line, and resets the board. One session per boot is intentional: no recorder
state survives into the next take.

## IMU subsystem

### Transport and detection

The IMU is on SPI2. WHO_AM_I selects the driver:

| Sensor | Role | Clocking |
|---|---|---|
| ICM-45686 | primary, custom icm-module | 32.000 kHz CLKIN generated by LEDC on GPIO27 |
| LSM6DSV | experimental, third-party module with the same breakout footprint | 1.6 kHz data-enable (DEN) on GPIO27, internal ODR |

GPIO27 is released before detection and driven only after the driver is known.
Starting a 32 kHz clock into an LSM6DSV DEN input is outside its specified
range, so the order matters.

### Sample grid

Both drivers produce samples on a monotonic 1.6 kHz grid. The grid period is
chosen once per boot:

- the ICM, clocked from the P4's crystal-derived 32 kHz CLKIN, uses the nominal
  period;
- otherwise the measured period is accepted when two windows agree;
- a suspect measurement keeps the crystal-locked nominal period and is
  reported in metadata instead of silently changing the rate.

Samples that arrive late are clamped forward so timestamps never go backward.
The first sample after a FIFO overflow is marked with flag bit 0. Unknown flag
bits are reserved.

### Zero-rate offset calibration

Calibration estimates the gyro bias and the accelerometer offset that makes
the gravity vector's magnitude one g.

Gates:

- up to six settle checks at 500 ms intervals, with acceleration and rate below
  the stillness limits; two consecutive still checks are enough to proceed;
- a 500 ms pre-acquire pause, then a 3 s acquisition window;
- a missing gravity axis, a sample timeout, or a bias outside the plausibility
  limits aborts the result;
- motion during settle or acquisition aborts the attempt.

A successful bias is saved in NVS under the sensor name. On the next boot a
failed fresh calibration restores the stored bias only if it still passes the
plausibility limits. The applied bias is subtracted from every raw record and
recorded in `p4/meta.json`.

### VQF

VQF 2.1.2 is vendored under `components/vqf/` with its MIT notice. The
timestamped adapter is original code and converts the 1.6 kHz sample stream to
timestamped gyro updates. The adapter clamps a variable step to 0.5-2 nominal
periods and rescales the gyro for the actual step. The filter runs in the
logger task, so a slow SD write does not change the sample timestamps.

## Acoustic command link

The link is a two-tone differential Morse code. It uses the phone speaker and
the board microphone through the ES8311 codec.

| Symbol | Tone |
|---|---|
| dot | 6 kHz |
| dash | 3 kHz |

Each command is a single letter sent twice with a 500 ms repeat gap. The
receiver accepts a message only when both copies agree.

| Kind | Attempt 1 | Attempt 2 | Attempt 3 |
|---|---|---|---|
| Start | `S` (dot dot dot) | `U` (dot dot dash) | `O` (dash dash dash) |
| Stop | `E` (dot) | `N` (dash dot) | `G` (dash dash dot) |

The attempt letter is the message identity. When the phone sends attempt 2,
the recorder echoes attempt 2; both sides know which emission to anchor on and
cannot attribute an acknowledgement to the wrong retry.

Timing:

- element 80 ms, intra-letter gap 60 ms;
- message repeat gap 500 ms;
- receiver turn-around quiet 500 ms (maximum wait 1 s);
- local reverb mute 300 ms after transmitting;
- decoder block 5 ms, 48 kHz mono, Goertzel bins at 3 and 6 kHz;
- a tone needs 8 of 12 votes inside the element window.

The decoder also tracks noise, symbol, letter, unconfirmed-copy, and mismatch
aborts. Those counters appear in both metadata files as `morse_rx`.

Boot beeps use the same output path:

- one 1000 Hz / 150 ms tone at boot start;
- two 2000 Hz / 120 ms tones at ready;
- three 1000 Hz / 120 ms tones on a latched write failure.

## Storage and SD

The logger writes two packed little-endian files:

- `p4/imu_raw.bin`: 92-byte header, 44-byte raw records, 16-byte footer;
- `p4/vqf_fused.bin`: same header, 32-byte records with scalar-first
  quaternions.

Sequence numbers start at zero. A clean finalization writes a footer with the
record count and then `p4/meta.json`. The metadata records SD provenance,
calibration, measured period, rate source, sync times, queue and FIFO counters,
write status, and decoder counters.

Storage rules:

- GPIO45 is active low and must be driven low before mounting.
- The SD pad ring needs LDO channel 4.
- The default link is 4 MHz, 4-bit. The session needs about 122 kB/s.
- Both source buffers are aligned for DMA.
- The logger syncs every 2 s and records the worst flush duration.
- A failed write latches; the session stops and finalizes rather than
  retrying into a damaged file.

### SD slots and profiles

| Profile | C6/SNTP | Slot order | Behaviour on slot-1 mount |
|---|---|---|---|
| `default` | no | slot 1 first | no radio available |
| `sntp` | yes | slot 0 first | SNTP marked `sd-slot-conflict` |

Slot 0 uses the dedicated IOMUX pads; slot 1 uses the GPIO matrix. Both paths
share the same six pins, and the C6 also uses slot 1. Metadata records the slot,
bus, width, frequency, and card identity.

## Time and SNTP

`time_sync` exposes a monotonic nanosecond clock and a UTC clock. UTC is valid
only after a successful SNTP step or when the real-time clock is already on a
valid UTC base. The session date is `YYYYMMDD` when UTC is valid and `undated`
otherwise.

The optional SNTP profile performs one boot-time synchronization. Each server
gets up to three requests, and the lowest-RTT valid reply wins. The exchange:

- validates the reply mode, version, leap indicator, stratum, originate
  timestamp, and era;
- converts NTP seconds to Unix seconds with the 2036 era wrap;
- computes offset and round-trip time from the four wire timestamps;
- rejects short, invalid, kiss-of-death, and alarm replies;
- writes the result into `meta.json.ntp`.

Once the ready state is reached, or once any session has started, the clock is
step-locked. No mid-session step is allowed; the acoustic link and gyro
correlation handle the fine alignment offline. A build without the profile
records `disabled` in the NTP provenance and uses the monotonic base.

## Console

The CH343 port presents a `p4>` prompt. Commands are diagnostics; they are
refused while a session is armed.

| Command | Effect |
|---|---|
| `calibrate` | Run the zero-rate offset calibration and store a valid result |
| `sdtest [MB] [chunkKB] [slot]` | Write, sync, and read back a test file; slot may be `0`, `1`, or `auto` |
| `sdsession [seconds]` | Write at the session rate for a bounded time |
| `sdset <MHz> <width>` | Change the link and remount; width is 1 or 4 |
| `ntp` | Print SNTP status and provenance |
| `ntp sync` | Run an SNTP exchange if the clock is not step-locked |
| `help` | List commands |

The test commands remove their files when the card is still writable.

## Build profiles

- **default**: SD-only. No ESP-Hosted, no C6 initialization, no SNTP. The card
  is tried on slot 1 first because the card-only build leaves that slot free.
- **sntp**: enables ESP-Hosted and one boot-time SNTP exchange. The card is
  tried on slot 0 first so slot 1 remains available for the C6 link. A slot-1
  fallback disables SNTP for that boot.

Both profiles share the same session format and console.

## Known limitations

- The LSM6DSV path is experimental; its ODR and data-enable alignment need
  validation across modules.
- SNTP only seeds the UTC base. It is not the synchronization mechanism.
- The SD clock is capped at 4 MHz. Raising it requires a long write soak on the
  actual card and socket.
- A write failure ends the session early; there is no retry into the same file.
- The firmware records one session per boot.
- The RF path requires matching ESP-Hosted firmware on both sides of the SDIO
  link.

## Host tests

Pure logic has host tests that need no ESP-IDF installation:

```bash
cd firmware
./test/run.sh
```

They cover the sample grid and period policy, FIFO count parsing, ZRO
calibration, Morse grammar and message assembly, SD test planning, and SNTP
wire/clock math.

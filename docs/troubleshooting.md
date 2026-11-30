# Troubleshooting

Start with the recorder's console and the session metadata. Most failures leave
a counter, a flag, or a gate reason that names the condition.

## SD card does not mount

Typical console evidence: `sdmmc` init fails and the mount returns
`ESP_ERR_TIMEOUT` (`0x107`).

Check, in order:

1. **Card power.** GPIO45 is active low. A high level removes power. Verify the
   firmware drives it low before mounting.
2. **SD I/O LDO.** The P4 pad ring needs LDO channel 4. Without it the
   controller times out even with the card rail powered.
3. **Slot.** Both slots share pins. Try `sdtest 32 32 0` and
   `sdtest 32 32 1` from the console. The firmware normally tries the profile's
   preferred slot first and falls back.
4. **Card format.** FAT32 and exFAT are supported. If an exFAT card reports
   `FR_NO_FILESYSTEM`, apply the FatFs patch described in `firmware/README.md`.
5. **Physical contact.** Reseat the card, inspect the socket, and try a
   different card. A card that mounts but fails writes is not a mount problem;
   see the next section.

A card that mounts on slot 1 in the SNTP profile blocks the C6 SDIO link for
that boot. The metadata reports `sd-slot-conflict`; SNTP is skipped.

## Writes stall or the session ends with three beeps

Three low tones mean a write failure latched. The session finalizes early and
`p4/meta.json` records `write_failed` and `write_errors`.

- Run `sdtest` and `sdsession` on the card. A failure there is a card or link
  problem, not a session-logic problem.
- Check `max_sync_ms`. A large value means the card is stalling during flush.
- The link is capped at 4 MHz for a reason. Do not raise it permanently to work
  around a slow card; use `sdset 4 4` and retest.
- Replace the card if it repeatedly fails. Do not reuse a session directory
  after a write failure; the log is short or partial.

## Card works, then fails after a while

Suspect the card, the socket, or the power rail rather than the firmware. A
card that works cold and fails warm is failing its own write path. Clean the
contacts, reseat the card, and run a long `sdsession` soak. The 40, 20, and
10 MHz stalls observed on this board were card-independent and are why the
default remains 4 MHz.

## No boot beeps

- Confirm the board is powered and the console shows boot output.
- The codec is at I2C address 0x18 on SDA GPIO7 / SCL GPIO8. Reversed pins
  produce NACKs and no audio.
- The speaker amplifier enable is GPIO53, active high. A floating pin leaves
  the amplifier muted.
- If the console says audio init failed, the board continues for diagnostics
  but cannot start a session.

One boot beep followed by silence means boot stopped between the start marker
and the ready marker: check the console for SPI, IMU, or SD errors.

## Start request is not acknowledged

The P4 echoes only when it can answer at least 1.2 s before the boundary.

- Confirm the phone speaker is audible and the P4 microphone is not covered.
- Reduce room noise and echo. The decoder rejects noise, unconfirmed copies,
  and mismatched copies.
- Check `morse_rx` in both metadata files. `abort_votes`, `abort_noise`,
  `abort_symbols`, `abort_letter`, `abort_unconfirmed`, and `abort_mismatch`
  identify the failing stage.
- Retry. The attempt letter changes (`S`, `U`, `O`), and the echo names the
  attempt both sides anchored on.
- If every attempt fails, check the speaker volume, microphone gain, and the
  physical path. A phone case that blocks the speaker can be enough.

A stop request uses different letters (`E`, `N`, `G`). Do not confuse a
repeated start attempt with a failed stop.

## Video has green or black frames

The video integrity scan classifies every decoded frame. A file with correct
container metadata can still contain unfilled buffers.

- The app configures preview as stream 0 and recording as stream 1. This order
  avoids a HAL that decimates the first stream index.
- Some devices reject preview plus recording in a high-speed session. The app
  retries with the recorder alone and records `preview: "unsupported"`. The
  video should still be valid; re-record if it is not.
- Run `p4slam-video-integrity` on the file. Green or black fractions above 1%
  mean the take is unusable for VIO or calibration.
- Persistent corruption points at the device's camera HAL or an unsupported
  mode. Try another candidate resolution or another device.

Row banding from a flickering light is different from green frames. Use
`tools/deflicker_rows.py` offline when the frames are otherwise valid.

## VIO is rejected

Read `acceptance.json`. Each gate lists its measured value, threshold, and
reason.

| Gate failure | Typical cause | Action |
|---|---|---|
| video / texture | blank wall, defocus, underexposure, encoder artifacts | relight, add texture, refocus, re-record |
| VIO log feature loss | fast motion, occlusion, low texture | slow down, keep the scene in view |
| static init | moved during the first seconds | hold still longer after start |
| extrinsic | wrong mount measurement or unfrozen calibration | remeasure `T_BC0`, freeze the seed |
| GT floor | attitude disagrees with gravity on a still segment | check the quaternion convention and calibration |
| GT gravity | world frame is not gravity-aligned | inspect static init and the IMU stream |
| continuity | attitude jump, timestamp gap, non-finite row | rerun VIO; if it repeats, inspect the video and log |

Position jumps alone are flagged, not fatal, for an orientation GT. Use
`--position-policy reject` only when translation is part of the result.

A rejected GT is moved to `gt_orientation.rejected.csv`. Renaming it back does
not make it accepted; fix the cause and rerun.

## Composer refuses to run

- `--vio rvio2`, `--settings`, and `--session` are required. There is no
  fallback estimator.
- `composer/vio_imu.csv` must exist. Run the analysis clock stage first:
  `p4slam-pipeline SESSION --stop-after clock`.
- If the settings file is the shipped example, the run is a placeholder smoke
  test. Calibrate the camera and mount before treating the GT as data.
- If the local OpenCV is not found, set an RPATH or, from the repository root,
  `LD_LIBRARY_PATH="$PWD/composer/deps/opencv-install/lib"`.

## Clock fit looks wrong

- Confirm the two halves belong to the same take. `p4slam-pair` scores the
  candidate pair before merging.
- The gyro correlation needs motion. A take that is almost entirely still has
  little signal; the acoustic seed and boundary still provide a coarse offset,
  but the drift estimate is weak.
- Check the acoustic ties. A missing acknowledgement leaves a one-way tie with
  the air-path delay.
- A UTC column with a backward step is rebuilt from the monotonic column and
  reported in the QA flags. The phone recorder pins its base at session start,
  so this is mainly a guard for older or externally produced logs. Do not edit
  the CSV by hand.
- If the P4 is on its monotonic base, the common timeline starts from the
  boundary seed, not from a shared numeric range. That is expected.

## NTP did not synchronize

- The default profile has no SNTP by design. Build the `sntp` profile to enable
  it.
- The card must mount on slot 0. A slot-1 mount disables the C6 link for that
  boot and records `sd-slot-conflict`.
- Check that the access point is 2.4 GHz and reachable, and that the C6 runs
  matching ESP-Hosted firmware.
- `p4> ntp` prints state, server, offset, and round-trip time.
- Once the clock is step-locked, `ntp sync` refuses to step it. This is
  deliberate: a mid-session step would break the sample timeline.
- A session without UTC is still valid. It records `time_base: "monotonic"` and
  relies on the acoustic seed and gyro fit.

## The board does not reset or boot reliably

- Inspect the reset button and its contact. An oxidized or intermittent reset
  contact looks like a firmware hang.
- Check the USB-C cable and the CH343 console. The native USB pins are on a
  separate header, not the USB-C connector.
- The board records one session per boot. If a second start request is ignored,
  the board is still finalizing or has not reset; wait for the ready beeps.
- Power-cycle only after the session has finalized. Pulling power during a
  write leaves a short log; the analysis can repair it to a valid prefix, but
  the tail is gone.

## Host test or build failures

- Firmware host tests need only a C++ compiler: `cd firmware && ./test/run.sh`.
- Composer needs Eigen and OpenCV. Run `composer/scripts/build_deps.sh` once;
  CMake prefers `composer/deps/` when present.
- Analysis tests need the package installed with its dev extra:
  `uv pip install -e ".[dev]"`.
- Android unit tests need JDK 17 and the Gradle wrapper. Missing
  `local.properties` is the usual SDK error.
- Tools tests can be run with `python3 -m unittest discover -s tools/tests`;
  the row-normalisation test is skipped when NumPy is absent.

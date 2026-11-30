# Third-party notices

This project combines original code with third-party components. The
authoritative license texts are distributed with the components or linked
below.

## R-VIO2

- Project: R-VIO2 (robust visual-inertial odometry)
- License: GPL-3.0-or-later
- Upstream: https://github.com/rpng/R-VIO2
- Pinned source: commit `55770fcaae2763fcba454289c7b966b32b126dd3`
- Use: `p4-vio` links a plain C++ port; the repository as a whole is
  GPL-3.0-or-later. The upstream license text is in
  `composer/third_party/rvio2/LICENSE`.

## VQF

- Project: VQF (versatile quaternion-based filter), version 2.1.2
- License: MIT
- Upstream: https://github.com/dlaidig/vqf
- Use: orientation filter in the firmware, with an original timestamped
  adapter.

## SlimeVR-derived driver portions

- Project: SlimeVR Tracker ESP firmware
- License: MIT (see upstream for the exact grant)
- Upstream: https://github.com/SlimeVR/SlimeVR-Tracker-ESP
- Use: register-level behavior for the LSM6DSV driver was re-derived from
  public datasheets and the upstream implementation; attribution is retained.

## ESP-Hosted

- Project: ESP-Hosted
- License: Apache-2.0
- Upstream: https://github.com/espressif/esp-hosted
- Use: optional Wi-Fi transport to the ESP32-C6 co-processor.

## ESP-IDF

- Project: Espressif IoT Development Framework
- License: Apache-2.0
- Upstream: https://github.com/espressif/esp-idf
- Use: firmware build framework and drivers.

## Gradle wrapper

- Project: Gradle
- License: Apache-2.0
- Upstream: https://gradle.org
- Use: build bootstrap for the Android recorder (`gradle/wrapper/`).

## Audio codec component

- Component: `espressif/esp_codec_dev`
- License: Apache-2.0
- Upstream: https://components.espressif.com/components/espressif/esp_codec_dev
- Use: ES8311 configuration in the firmware.

## Build-time dependencies

These are fetched or supplied by the build environment and are not vendored in
this repository:

- Eigen 3.4.0, MPL-2.0, <https://eigen.tuxfamily.org> — linear algebra headers
  used by `p4-vio` and `p4-calib`.
- OpenCV 4.10 or newer, Apache-2.0, <https://opencv.org> — calibration,
  feature detection, and video frame access in `p4-vio` and `p4-calib`.

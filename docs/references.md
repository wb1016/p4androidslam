# References

Datasheets are not redistributed with this repository. Use the manufacturer's
current revision; the register values in the source are named constants with
the part they belong to.

## Hardware

- Espressif ESP32-P4 product page and datasheet:
  <https://www.espressif.com/en/products/socs/esp32-p4>
- Espressif ESP32-C6 product page:
  <https://www.espressif.com/en/products/socs/esp32-c6>
- Waveshare ESP32-P4-WIFI6 board wiki:
  <https://www.waveshare.com/wiki/ESP32-P4-WIFI6>
- TDK InvenSense ICM-45686:
  <https://invensense.tdk.com/products/motion-tracking/6-axis/icm-45686/>
- ST LSM6DSV:
  <https://www.st.com/en/mems-and-sensors/lsm6dsv.html>
- Everest Semiconductor ES8311 audio codec:
  <http://www.everest-semi.com/>
- WCH CH343 USB-UART bridge:
  <https://www.wch-ic.com/products/CH343.html>

The development board's 40-pin header, microSD wiring, codec pins, and C6 SDIO
map are covered in [`hardware.md`](hardware.md). The custom carrier and IMU
module are described in [`../hardware/README.md`](../hardware/README.md).

## Firmware and embedded software

- ESP-IDF documentation:
  <https://docs.espressif.com/projects/esp-idf/en/latest/esp32p4/>
- ESP-Hosted (host/co-processor transport):
  <https://github.com/espressif/esp-hosted>
- ESP-IDF component registry:
  <https://components.espressif.com/>
- FatFs:
  <http://elm-chan.org/fsw/ff/>
- VQF orientation filter:
  <https://github.com/dlaidig/vqf>
- SlimeVR tracker firmware (LSM6DSV register reference):
  <https://github.com/SlimeVR/SlimeVR-Tracker-ESP>

## Estimation and analysis

- R-VIO2:
  <https://github.com/rpng/R-VIO2>
- OpenCV:
  <https://opencv.org/>
- Eigen:
  <https://eigen.tuxfamily.org/>
- NumPy:
  <https://numpy.org/>
- h5py:
  <https://www.h5py.org/>
- pytest:
  <https://docs.pytest.org/>
- ffmpeg:
  <https://ffmpeg.org/>

## Time synchronization

- RFC 4330, Simple Network Time Protocol:
  <https://www.rfc-editor.org/rfc/rfc4330>
- NTP era and timestamp conversion:
  <https://www.rfc-editor.org/rfc/rfc5905>

## Android

- Camera2 overview:
  <https://developer.android.com/media/camera/camera2>
- Constrained high-speed capture sessions:
  <https://developer.android.com/reference/android/hardware/camera2/CameraDevice#createConstrainedHighSpeedCaptureSession>
- SensorManager:
  <https://developer.android.com/reference/android/hardware/SensorManager>
- Android Gradle plugin:
  <https://developer.android.com/build>
- Gradle:
  <https://gradle.org/>

## Third-party licenses

The authoritative license texts and pinned revisions are listed in
`THIRD_PARTY_NOTICES.md`. The repository is GPL-3.0-or-later because `p4-vio`
links the GPL-licensed R-VIO2 estimator. VQF, ESP-Hosted, ESP-IDF, and the
Gradle wrapper keep their own licenses.

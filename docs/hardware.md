# Hardware

The recorder is built from a vendor development board, a custom carrier, and a
small IMU module.

### Waveshare ESP32-P4-WIFI6
- ESP32-P4
- 32 MB QSPI flash
- CH343 USB-UART bridge
- microSD socket
- ES8311 audio codec
- speaker amplifier
- hardwired ESP32-C6 radio

### p4-carrier
The custom carrier adds the battery charger, battery-powered 3.3 V rail,
battery monitor divider, and IMU socket. Its power path, BOM, and header
routing are in [`../hardware/README.md`](../hardware/README.md).

### icm-module
The custom module carries one ICM-45686, a 14-pin LGA IMU, on the de facto
standard BMI160 breakout footprint. Its header pinout, BOM, and assembly notes
are in [`../hardware/README.md`](../hardware/README.md).

## Board summary

| Item | Value |
|---|---|
| Main SoC | ESP32-P4 on the Waveshare development board |
| Flash | 32 MB QSPI, GD25Q256 |
| Radio | ESP32-C6 connected over SDIO, 2.4 GHz only |
| Host link | CH343 USB-UART on GPIO37/38 |
| Native USB | Available on a separate header, not the USB-C connector |
| Console | 115200 baud on the CH343 port |
| RTC crystal | 32.768 kHz on GPIO0/GPIO1 |
| Development-board buck | MP1658, 3.3 V, enabled by a pulled-up `3V3_EN` |
| Development-board core buck | MP1658, 1.2 V, enabled by the P4 `EN_DCDC` pin |
| p4-carrier | 38.1 x 71.12 mm, two layers, 1.6 mm |
| icm-module | 12.95 x 15.49 mm, two layers, 1.6 mm |

GPIO34 and GPIO35 belong to the download-mode circuit. GPIO0 and GPIO1 are
reserved for the RTC crystal. The 40-pin GPIO header follows the Raspberry Pi
layout; the board's MIPI-CSI and MIPI-DSI connectors are unused here.

## Pin map

### IMU SPI

| Signal | GPIO | Notes |
|---|---:|---|
| SPI clock | 22 | SPI2 |
| SPI MOSI | 23 | SPI2 |
| SPI MISO | 20 | SPI2 |
| SPI chip select | 21 | Active low |
| IMU interrupt | 26 | INT1 from the module |
| IMU clock output | 27 | LEDC output, high impedance until detection |

GPIO27 is shared between two module types. For the ICM-45686 it supplies a
32.000 kHz CLKIN; for the LSM6DSV it supplies a 1.6 kHz data-enable signal.
The pin must stay high impedance until the WHO_AM_I exchange has selected a
driver, because a 32 kHz clock into an LSM6DSV data-enable input is outside its
specified range. The LEDC is stopped before any re-detection.

### microSD

| Signal | GPIO | Notes |
|---|---:|---|
| Clock | 43 | SDMMC |
| Command | 44 | SDMMC |
| Data 0 | 39 | SDMMC |
| Data 1 | 40 | SDMMC |
| Data 2 | 41 | SDMMC |
| Data 3 | 42 | SDMMC |
| Slot power enable | 45 | Active low |

GPIO45 drives the gate of a P-channel MOSFET. Driving it low powers the card;
driving it high removes power. The same six bus pins serve SDMMC slot 0
(dedicated IOMUX pads) and the GPIO-matrix routing used for slot 1.

### Audio codec and speaker

| Signal | GPIO | Notes |
|---|---:|---|
| I2C SDA | 7 | ES8311 control |
| I2C SCL | 8 | ES8311 control |
| I2S MCLK | 13 | Codec master clock |
| I2S SCLK | 12 | Bit clock |
| I2S LRCK | 10 | Word clock |
| I2S DSDIN | 9 | Playback into the codec |
| I2S ASDOUT | 11 | Capture from the codec |
| PA enable | 53 | NS4150B, active high |

The ES8311 is at I2C address 0x18. The speaker amplifier is muted by a 10 kΩ
pull-down when GPIO53 is not driven. The on-board microphone is wired to the
codec and is the input for the acoustic command link.

### ESP32-C6 SDIO

| Signal | GPIO | Notes |
|---|---:|---|
| SDIO clock | 18 | Slot 1 |
| SDIO command | 19 | Slot 1 |
| SDIO data 0 | 14 | Slot 1 |
| SDIO data 1 | 15 | Slot 1 |
| SDIO data 2 | 16 | Slot 1 |
| SDIO data 3 | 17 | Slot 1 |
| C6 enable/reset | 54 | Reset pulse |
| C6 boot strap | 6 | Also on the C6 header |

The C6 shares SDMMC slot 1 with the microSD fallback path, so a card that
mounts on slot 1 prevents the radio link from being used in the same boot.

### Other pins

| Function | GPIO |
|---|---:|
| Console UART RX | 37 |
| Console UART TX | 38 |
| Battery divider | 49 |

The console UART is the CH343 bridge. The battery divider is a 100 kΩ / 240 kΩ
network on the carrier; the firmware does not sample it.

## Power

The development board takes 5 V through its USB-C connector or its 5 V header
pin. Its main buck produces 3.3 V and is enabled by a 100 kΩ pull-up, so it
starts without firmware intervention. Its core buck produces 1.2 V and is
controlled by the P4.

The carrier has a separate power path: a power-only USB-C input feeds an
IP2312U charger for a single-cell battery, and an RT8097 buck produces the
carrier's 3.3 V rail. D1 lets the battery feed the development board's 5 V pin.
The schematic-level details and BOM are in
[`../hardware/README.md`](../hardware/README.md).

The microSD slot has its own switched rail. Firmware must drive GPIO45 low
before mounting and should leave it low while the card is in use. Cutting and
restoring the rail is also the recovery path for a card left in a bad state by
a failed write. The P4's on-chip SD LDO channel 4 must be acquired for the pad
ring; without it the controller reports timeouts even with the card rail
powered.

The codec and the I2S microphone run from an always-on 3.3 V LDO on the
development board. The speaker amplifier is powered from the same rail and is
enabled only while tones are being emitted.

## IMU module

The custom module holds one ICM-45686 and the passives required by its
datasheet. It exposes power, SPI, interrupt, and the shared clock/data-enable
pin on two 1x6 headers that mate with the carrier socket, and it uses the de
facto standard BMI160 breakout footprint. It does not carry a crystal; the
ICM-45686 takes its 32 kHz clock from the P4. Header pinout and BOM are in
[`../hardware/README.md`](../hardware/README.md).

The experimental LSM6DSV path uses a separately sourced module with the same
breakout footprint, not the custom board. It receives a 1.6 kHz data-enable
signal on the same shared pin.

## Errata and bring-up notes

1. SD power is active low. A high level on GPIO45 removes power and every
   mount attempt fails with a timeout. This was mistaken for a broken slot
   during early bring-up.
2. The SD I/O LDO must be acquired. The P4's on-chip SD LDO channel 4
   supplies the pad ring. Without it, the controller reports timeouts even
   though the card rail is powered.
3. The SD link is capped at 4 MHz. 40, 20, and 10 MHz produced
   card-independent write stalls on this board and cable combination. The
   session only needs about 122 kB/s, so 4 MHz has ample margin.
4. GPIO27 must stay high impedance until the IMU is identified. Starting
   the LEDC before detection can drive a data-enable input at the wrong
   frequency.
5. I2C SDA is GPIO7 and SCL is GPIO8. Reversing them makes every codec
   transaction fail with a NACK.
6. The C6 uses SDMMC slot 1. The optional SNTP profile therefore requires
   the microSD to stay on slot 0. If the card falls back to slot 1, the firmware
   skips the radio link and records on the monotonic clock.
7. Slot 0 and slot 1 share pins. The firmware records which slot and bus
   actually mounted in every session's metadata.
8. The carrier's USB-C port carries power only. Flashing and the console
   use the development board's CH343 connector.

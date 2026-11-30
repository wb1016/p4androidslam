# Custom hardware

This directory describes the two custom boards for the recorder: the
p4-carrier and the icm-module. The ESP32-P4 development board is a vendor
product; the full-system wiring, including its pins and errata, is in
[`../docs/hardware.md`](../docs/hardware.md).

The KiCad projects are in `p4-carrier/` and `icm-module/`. The tables below are
the electrical summary to use when building or checking an assembly.

## p4-carrier

The carrier plugs onto the development board's 2x20 pin headers and adds:

-   a single-cell Li-Po charger and battery connector;
-   a battery-powered 3.3 V buck for the P4 header rail and the IMU socket;
-   a battery monitor divider to GPIO49;
-   a socket for the IMU module;
-   a power-only USB-C charger input.

The board is 38.1 x 71.12 mm, two layers, 1.6 mm.

### Power path

The carrier's USB-C connector is a charger input, not a data port. VBUS feeds
the IP2312U switching charger, which charges a single-cell battery on J1. The
two USB-C CC pins have 5.1 kΩ sink resistors.

The battery feeds an RT8097 buck that produces the carrier's 3.3 V rail. A SPDT
switch drives the `SW_EN` net, and a 100 kΩ pull-down keeps the rail off when
the switch is open. The 3.3 V rail appears on the P4 header's 3V3 pin and
supplies the IMU socket. D1, a 1N5819WS Schottky diode, also connects the
battery to the P4 header's 5 V pin, so the carrier can power the development
board from the battery.

The battery monitor is a 100 kΩ / 240 kΩ divider to GPIO49. The firmware does
not sample it.

### Carrier-to-P4 routing

The carrier connects only a subset of the development board's 40-pin headers:

| P4 header pin | GPIO or rail | Carrier net |
|---:|---|---|
| 10 | GPIO49 | Battery divider |
| 27 | GPIO27 | IMU clock/data-enable |
| 29 | GPIO26 | IMU interrupt |
| 31 | GPIO23 | SPI2 MOSI |
| 32 | GPIO22 | SPI2 clock |
| 34 | GPIO21 | IMU chip select |
| 35 | GPIO20 | SPI2 MISO |
| 36 | 3V3 | Carrier 3.3 V rail |
| 39 | 5V | Battery through D1 |

### BOM summary

| Designator | Part | Package | Notes |
|---|---|---|---|
| U1 | RT8097CHGB | SOT-23-5 | 3.3 V buck from the battery |
| U2 | 2x20 socket | 2.54 mm | Mates with the P4 board headers |
| U3 | IP2312U-VSET | SOP8 with pad | Single-cell switching charger |
| U4 | 2x6 socket | 2.54 mm | IMU module socket |
| J1 | Molex 532610271 | PicoBlade 1x2 | Battery input |
| J2 | USB-C power-only receptacle | HRO TYPE-C-31-M-17 | Charger input |
| SW1 | SPDT header | 1x3, 2.54 mm | Pulls `SW_EN` to battery or ground |
| D1 | 1N5819WS | SOD-323 | Battery feed to the P4 5 V pin |
| LD1 | LED | 0805 | Charge status |
| L1, L2 | APH252012C1R0MP01 | 1.0 µH | Buck and charger inductors |
| C1 | 22 µF | 0805 | 3.3 V bulk |
| C2, C3, C4 | 10 µF | 0805 | Battery and buck input bypass |
| C5 | 10 µF | 0805 | USB-C input bypass |
| R1 / R3 | 90 kΩ / 20 kΩ | 0603 | Buck feedback divider |
| R2 | 100 kΩ | 0603 | `SW_EN` pull-down |
| R4 / R5 | 100 kΩ / 240 kΩ | 0603 | Battery monitor divider |
| R6, R8 | 1 kΩ | 0603 | Charger configuration |
| R7 | 1 kΩ | 0603 | LED series resistor |
| R9 | 51 kΩ | 0603 | Charger NTC network |
| R10, R11 | 5.1 kΩ | 0603 | USB-C CC sink resistors |

## icm-module

The module carries one ICM-45686 and the passives required by its datasheet on a 12.95 x 15.49 mm two-layer board.
It uses the de facto standard BMI160 breakout footprint.
It does not carry a crystal: the ICM-45686 takes a 32.000 kHz CLKIN from the P4 through the shared clock/data-enable pin.

### Header pinout

| Header | Signals |
|---|---|
| J1 | VCC, GND, SCLK, MOSI, CS, MISO |
| J2 | Second chip select, INT1, INT2/RTC, clock/data-enable, auxiliary SPI pads |

The carrier socket connects VCC, GND, SCLK, MOSI, CS, MISO, INT1, and the
clock/data-enable line. The module's second chip select, INT2/RTC, and
auxiliary SPI pads are not routed on the carrier.

### BOM summary

| Designator | Part | Package | Notes |
|---|---|---|---|
| U1 | ICM-45686 | LGA-14, 3x2.5 mm, 0.5 mm pitch | 6-axis IMU |
| J1, J2 | 1x6 pin header | 2.54 mm | Power, SPI, interrupt, clock |
| C1 | 10 µF | 0603 | Supply bulk |
| C2 | 1 µF | 0603 | Decoupling |
| C3 | 100 nF | 0402 | Decoupling |
| R1, R2, R5, R6 | 10 kΩ | 0603 | Pull-ups |
| R3, R4, R7, R8 | 100 kΩ | 0603 | Pull-ups |

Values may change per module build; verify the assembly before applying power.

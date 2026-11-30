#pragma once

// Board pin assignments for the ESP32-P4 recorder. Every constant is a GPIO
// number; peripherals and active levels are documented next to the signal.
// See docs/hardware.md for the board description and errata.

namespace app_pins {

// ---- IMU on SPI2 ----
inline constexpr int kImuSclk = 22;
inline constexpr int kImuMosi = 23;
inline constexpr int kImuMiso = 20;
inline constexpr int kImuCs = 21;       // active low
inline constexpr int kImuInterrupt = 26;
inline constexpr int kImuClockOut = 27; // LEDC; ICM CLKIN or LSM DEN

// ---- microSD, SDMMC slot 0 pins reused by slot 1 ----
inline constexpr int kSdClk = 43;
inline constexpr int kSdCmd = 44;
inline constexpr int kSdD0 = 39;
inline constexpr int kSdD1 = 40;
inline constexpr int kSdD2 = 41;
inline constexpr int kSdD3 = 42;
inline constexpr int kSdPowerEnable = 45; // active low: low powers the card
inline constexpr int kSdPowerOnLevel = 0;
inline constexpr int kSdPowerOffLevel = 1;
inline constexpr int kSdLdoChannel = 4;

// ---- ES8311 codec ----
inline constexpr int kI2cSda = 7;
inline constexpr int kI2cScl = 8;
inline constexpr int kI2sMclk = 13;
inline constexpr int kI2sSclk = 12;
inline constexpr int kI2sLrck = 10;
inline constexpr int kI2sDout = 9;  // codec playback input
inline constexpr int kI2sDin = 11;  // codec capture output
inline constexpr int kPaEnable = 53; // active high
inline constexpr int kCodecI2cAddress = 0x18;

// ---- ESP32-C6 SDIO link on SDMMC slot 1 ----
inline constexpr int kC6Clk = 18;
inline constexpr int kC6Cmd = 19;
inline constexpr int kC6D0 = 14;
inline constexpr int kC6D1 = 15;
inline constexpr int kC6D2 = 16;
inline constexpr int kC6D3 = 17;
inline constexpr int kC6Reset = 54;
inline constexpr int kC6BootStrap = 6;

// ---- Console UART through the CH343 bridge ----
inline constexpr int kConsoleRx = 37;
inline constexpr int kConsoleTx = 38;

// ---- Reserved by the board ----
inline constexpr int kRtcCrystalP = 0;
inline constexpr int kRtcCrystalN = 1;
inline constexpr int kDownloadStrap0 = 34;
inline constexpr int kDownloadStrap1 = 35;
inline constexpr int kBatterySense = 49; // not sampled by this firmware

}  // namespace app_pins

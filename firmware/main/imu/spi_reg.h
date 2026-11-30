#pragma once

#include <cstddef>
#include <cstdint>

#include "driver/spi_master.h"

// Register access shared by the supported IMU families. Both use a command
// byte with bit 7 set for reads and the register address in bits 6:0. The bus
// has one device and is used from one task at a time, so the static DMA
// buffers need no lock.

namespace spi_reg {

constexpr size_t kMaxBurst = 1536;

uint8_t read8(spi_device_handle_t device, uint8_t address);
void write8(spi_device_handle_t device, uint8_t address, uint8_t value);
bool readBurst(spi_device_handle_t device, uint8_t address, uint8_t* out,
               size_t length);

}  // namespace spi_reg

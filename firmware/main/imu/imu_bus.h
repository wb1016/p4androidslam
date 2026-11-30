#pragma once

#include <cstdint>

#include "driver/spi_master.h"

namespace imu_bus {

// Initialize SPI2 for the IMU and return its device handle.
bool init(spi_device_handle_t* device);

}  // namespace imu_bus

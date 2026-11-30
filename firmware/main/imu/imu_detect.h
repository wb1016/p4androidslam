#pragma once

#include <cstdint>
#include <memory>

#include "driver/spi_master.h"
#include "imu/imu_driver.h"

namespace imu_detect {

struct Result {
    std::unique_ptr<ImuDriver> driver;
    uint8_t who_am_i = 0;
};

Result detect(spi_device_handle_t device);

}  // namespace imu_detect

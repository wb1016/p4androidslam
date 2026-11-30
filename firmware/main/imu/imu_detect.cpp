#include "imu_detect.h"

#include <cstdio>

#include "imu/drivers/icm45686_driver.h"
#include "imu/drivers/lsm6dsv_driver.h"
#include "imu/spi_reg.h"

namespace imu_detect {

Result detect(spi_device_handle_t device) {
    Result result;
    const uint8_t icm_id = spi_reg::read8(device, imu::Icm45686Driver::kWhoAmIReg);
    if (icm_id == imu::Icm45686Driver::kWhoAmIValue) {
        result.driver = std::make_unique<imu::Icm45686Driver>(device);
        result.who_am_i = icm_id;
        return result;
    }

    const uint8_t lsm_id = spi_reg::read8(device, imu::Lsm6dsvDriver::kWhoAmIReg);
    if (imu::Lsm6dsvDriver::whoAmIMatches(lsm_id)) {
        result.driver = std::make_unique<imu::Lsm6dsvDriver>(device);
        result.who_am_i = lsm_id;
        return result;
    }

    std::printf("[imu_detect] no supported sensor (ICM=0x%02x LSM=0x%02x)\n",
                icm_id, lsm_id);
    return result;
}

}  // namespace imu_detect

#include "imu_bus.h"

#include "app_pins.h"
#include "driver/spi_master.h"

namespace imu_bus {

bool init(spi_device_handle_t* device) {
    if (!device) return false;

    spi_bus_config_t bus = {};
    bus.mosi_io_num = app_pins::kImuMosi;
    bus.miso_io_num = app_pins::kImuMiso;
    bus.sclk_io_num = app_pins::kImuSclk;
    bus.quadwp_io_num = -1;
    bus.quadhd_io_num = -1;
    bus.max_transfer_sz = 4096;
    if (spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO) != ESP_OK) {
        return false;
    }

    spi_device_interface_config_t config = {};
    config.clock_speed_hz = 10 * 1000 * 1000;
    config.mode = 0;
    config.spics_io_num = app_pins::kImuCs;
    config.queue_size = 4;
    if (spi_bus_add_device(SPI2_HOST, &config, device) != ESP_OK) {
        return false;
    }
    return true;
}

}  // namespace imu_bus

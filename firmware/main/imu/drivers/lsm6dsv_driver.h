#pragma once

#include <cstdint>

#include "driver/spi_master.h"
#include "imu/imu_driver.h"
#include "imu/sample_grid.h"
#include "sync/time_sync.h"

namespace imu {

class Lsm6dsvDriver final : public ImuDriver {
public:
    explicit Lsm6dsvDriver(spi_device_handle_t device) : device_(device) {}

    const char* name() const override { return "LSM6DSV"; }
    ImuClockSource clockSource() const override {
        return ImuClockSource::InternalRC;
    }
    uint32_t actualOdrHz() const override { return odr_hz_; }

    bool start(uint32_t requested_odr_hz) override;
    size_t read(ImuSample* out, size_t capacity) override;

    void resetTimebase() override {
        resync_pending_ = false;
        grid_.reset(time_sync::nowUtcNs());
    }
    void setSamplePeriodNs(int64_t period_ns) override {
        grid_.setPeriod(period_ns);
    }
    int64_t samplePeriodNs() const override { return grid_.periodNs(); }
    uint32_t takeClampCount() override { return grid_.clampCount(); }
    uint32_t takeOverflowCount() override {
        const uint32_t count = overflow_count_;
        overflow_count_ = 0;
        return count;
    }

    static constexpr uint8_t kWhoAmIReg = 0x0F;
    static bool whoAmIMatches(uint8_t value) {
        return value == 0x6C || value == 0x70;  // LSM6DSV / LSM6DSV16X
    }

private:
    spi_device_handle_t device_;
    uint32_t odr_hz_ = 1600;
    SampleGrid grid_;
    uint32_t overflow_count_ = 0;
    bool resync_pending_ = false;
    float pending_gyro_[3] = {};
    float pending_accel_[3] = {};
    bool have_gyro_ = false;
    bool have_accel_ = false;
    float last_temp_c_ = 25.0f;
};

}  // namespace imu

#include "lsm6dsv_driver.h"

#include <cstring>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "imu/imu_clock.h"
#include "imu/spi_reg.h"
#include "sync/time_sync.h"

namespace imu {
namespace {

namespace reg {
constexpr uint8_t kCtrl1 = 0x10;
constexpr uint8_t kCtrl2 = 0x11;
constexpr uint8_t kCtrl3 = 0x12;
constexpr uint8_t kCtrl4 = 0x13;
constexpr uint8_t kCtrl6 = 0x15;
constexpr uint8_t kCtrl8 = 0x17;
constexpr uint8_t kDen = 0x51;
constexpr uint8_t kFifoCtrl1 = 0x07;
constexpr uint8_t kFifoCtrl3 = 0x09;
constexpr uint8_t kFifoCtrl4 = 0x0A;
constexpr uint8_t kFifoStatus = 0x1B;
constexpr uint8_t kFifoData = 0x78;
}  // namespace reg

constexpr uint8_t kTagGyro = 0x01;
constexpr uint8_t kTagAccel = 0x02;
constexpr uint8_t kTagTemp = 0x03;
constexpr uint8_t kOverrunLatched = 1 << 3;
constexpr uint8_t kOverrunInterrupt = 1 << 6;

constexpr uint8_t kInternalOdr1920 = 0b1010;
constexpr uint8_t kBatchDataRate1920 = 0b1010;
constexpr uint8_t kOdrTriggeredMode = 0b011;
constexpr float kGyroDpsPerLsb = 35.0f / 1000.0f;
constexpr float kAccelGPerLsb = 0.122f / 1000.0f;
constexpr float kTempCPerLsb = 1.0f / 256.0f;
constexpr size_t kWordBytes = 7;
constexpr size_t kMaxWords = 36;

}  // namespace

bool Lsm6dsvDriver::start(uint32_t requested_odr_hz) {
    (void)requested_odr_hz;
    odr_hz_ = 1600;

    spi_reg::write8(device_, reg::kCtrl3, 1 << 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    spi_reg::write8(device_, reg::kCtrl3, (1 << 6) | (1 << 2));

    spi_reg::write8(device_, reg::kCtrl6, 0b0011);  // gyro +/-1000 dps
    spi_reg::write8(device_, reg::kCtrl8, 0b01);    // accel +/-4 g

    // The mode must be armed while both sensors are powered down, then the ODR
    // is written in a second pass so the part starts up already triggered.
    spi_reg::write8(device_, reg::kCtrl1, (kOdrTriggeredMode << 4) | 0x00);
    spi_reg::write8(device_, reg::kCtrl2, (kOdrTriggeredMode << 4) | 0x00);
    spi_reg::write8(device_, reg::kCtrl1,
                    (kOdrTriggeredMode << 4) | kInternalOdr1920);
    spi_reg::write8(device_, reg::kCtrl2,
                    (kOdrTriggeredMode << 4) | kInternalOdr1920);

    // Active-high data-enable pulses from the P4.
    spi_reg::write8(device_, reg::kCtrl4, 1 << 0);
    spi_reg::write8(device_, reg::kDen, (1 << 6) | (1 << 4));

    spi_reg::write8(device_, reg::kFifoCtrl1, 128);
    spi_reg::write8(device_, reg::kFifoCtrl3,
                    (kBatchDataRate1920 << 4) | kBatchDataRate1920);
    spi_reg::write8(device_, reg::kFifoCtrl4, (0b11 << 4) | 0b110);

    return imu_clock::startDataEnable1600();
}

size_t Lsm6dsvDriver::read(ImuSample* out, size_t capacity) {
    if (!out || capacity == 0) return 0;
    if (!grid_.initialized()) resetTimebase();

    static uint8_t words_buffer[kMaxWords * kWordBytes];
    static size_t buffered_words = 0;
    static size_t buffered_pos = 0;
    size_t written = 0;

    while (written < capacity) {
        if (have_gyro_ && have_accel_) {
            ImuSample& sample = out[written++];
            std::memcpy(sample.gyro_dps, pending_gyro_, sizeof(pending_gyro_));
            std::memcpy(sample.accel_g, pending_accel_, sizeof(pending_accel_));
            sample.ts_ns = grid_.stamp();
            sample.temp_c = last_temp_c_;
            if (resync_pending_) {
                sample.flags |= kSampleFlagResync;
                resync_pending_ = false;
            }
            have_gyro_ = false;
            have_accel_ = false;
            continue;
        }

        if (buffered_pos < buffered_words) {
            const size_t offset = buffered_pos++ * kWordBytes;
            const uint8_t tag = words_buffer[offset] >> 3;
            int16_t xyz[3];
            std::memcpy(xyz, &words_buffer[offset + 1], sizeof(xyz));
            switch (tag) {
                case kTagGyro:
                    for (int axis = 0; axis < 3; ++axis) {
                        pending_gyro_[axis] = xyz[axis] * kGyroDpsPerLsb;
                    }
                    have_gyro_ = true;
                    break;
                case kTagAccel:
                    for (int axis = 0; axis < 3; ++axis) {
                        pending_accel_[axis] = xyz[axis] * kAccelGPerLsb;
                    }
                    have_accel_ = true;
                    break;
                case kTagTemp:
                    last_temp_c_ = 25.0f + xyz[0] * kTempCPerLsb;
                    break;
                default:
                    break;
            }
            continue;
        }

        uint8_t status[2] = {};
        if (!spi_reg::readBurst(device_, reg::kFifoStatus, status, 2)) break;
        size_t words = (static_cast<size_t>(status[1] & 0x01) << 8) | status[0];
        if (status[1] & (kOverrunLatched | kOverrunInterrupt)) {
            ++overflow_count_;
            resync_pending_ = true;
            have_gyro_ = false;
            have_accel_ = false;
            buffered_words = 0;
            buffered_pos = 0;
            grid_.reanchor(time_sync::nowUtcNs(),
                           static_cast<int64_t>(words / 2));
        }
        if (words == 0) break;
        if (words > kMaxWords) words = kMaxWords;
        if (!spi_reg::readBurst(device_, reg::kFifoData, words_buffer,
                                words * kWordBytes)) {
            break;
        }
        buffered_words = words;
        buffered_pos = 0;
    }
    return written;
}

}  // namespace imu

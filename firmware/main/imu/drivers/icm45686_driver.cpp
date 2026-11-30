#include "icm45686_driver.h"

#include <cstdio>
#include <cstring>

#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "imu/fifo_count.h"
#include "imu/imu_clock.h"
#include "imu/spi_reg.h"
#include "sync/time_sync.h"

namespace imu {
namespace {

namespace reg {
constexpr uint8_t kDeviceConfig = 0x7F;
constexpr uint8_t kPowerManagement0 = 0x10;
constexpr uint8_t kFifoCount = 0x12;
constexpr uint8_t kFifoData = 0x14;
constexpr uint8_t kAccelConfig = 0x1B;
constexpr uint8_t kGyroConfig = 0x1C;
constexpr uint8_t kFifoConfig0 = 0x1D;
constexpr uint8_t kFifoConfig3 = 0x21;
constexpr uint8_t kRtcConfig = 0x26;
constexpr uint8_t kIoPadScenarioOverride = 0x31;
}  // namespace reg

namespace ireg {
constexpr uint8_t kAddressHigh = 0x7C;
constexpr uint8_t kAddressLow = 0x7D;
constexpr uint8_t kData = 0x7E;
constexpr uint16_t kBaseTop1 = 0xA200;
constexpr uint16_t kBaseSys1 = 0xA400;
constexpr uint16_t kBaseSys2 = 0xA500;
constexpr int kAccessDelayUs = 4;

void write(spi_device_handle_t device, uint16_t address, uint8_t value) {
    spi_reg::write8(device, kAddressHigh, static_cast<uint8_t>(address >> 8));
    spi_reg::write8(device, kAddressLow, static_cast<uint8_t>(address & 0xFF));
    esp_rom_delay_us(kAccessDelayUs);
    spi_reg::write8(device, kData, value);
    esp_rom_delay_us(kAccessDelayUs);
}

uint8_t read(spi_device_handle_t device, uint16_t address) {
    spi_reg::write8(device, kAddressHigh, static_cast<uint8_t>(address >> 8));
    spi_reg::write8(device, kAddressLow, static_cast<uint8_t>(address & 0xFF));
    esp_rom_delay_us(kAccessDelayUs);
    const uint8_t value = spi_reg::read8(device, kData);
    esp_rom_delay_us(kAccessDelayUs);
    return value;
}

void updateBits(spi_device_handle_t device, uint16_t address, uint8_t mask,
                uint8_t value) {
    write(device, address, static_cast<uint8_t>((read(device, address) & ~mask) |
                                                value));
}
}  // namespace ireg

constexpr uint8_t kOdr1600Code = 0b0101;
constexpr uint8_t kGyroFullScale4000Dps = 0b0000;
constexpr uint8_t kAccelFullScale32G = 0b000;
constexpr float kGyroDpsPerLsb = 1.0f / 131.072f;
constexpr float kAccelGPerLsb = 1.0f / 16384.0f;
constexpr float kTempCPerLsb = 1.0f / 128.0f;
constexpr float kTempBiasC = 25.0f;
constexpr size_t kFifoRecordBytes = 20;
constexpr size_t kMaxRecordsPerRead = 32;
constexpr size_t kFifoHighWater = 350;
constexpr int16_t kInvalidReading = -32768;

#pragma pack(push, 1)
struct FifoRecord {
    uint8_t header;
    int16_t accel[3];
    int16_t gyro[3];
    uint16_t temperature;
    uint16_t timestamp;
    uint8_t low_nibbles[3];
};
#pragma pack(pop)
static_assert(sizeof(FifoRecord) == kFifoRecordBytes, "ICM FIFO record layout");

}  // namespace

bool Icm45686Driver::start(uint32_t requested_odr_hz) {
    (void)requested_odr_hz;
    odr_hz_ = 1600;

    spi_reg::write8(device_, reg::kDeviceConfig, 0b11);
    vTaskDelay(pdMS_TO_TICKS(35));

    // Route the module's INT2 pad to the external clock input before driving it.
    spi_reg::write8(device_, reg::kIoPadScenarioOverride, (1 << 2) | 2);
    if (!imu_clock::startExternal32k()) return false;

    // RTC mode with the low-power clock select, but without alignment.
    ireg::updateBits(device_, ireg::kBaseTop1 | 0x58, 1 << 4, 1 << 4);
    spi_reg::write8(device_, reg::kRtcConfig, 1 << 5);

    // I3C STC would take priority over the interpolator; keep it disabled.
    ireg::updateBits(device_, ireg::kBaseTop1 | 0x68, 1 << 2, 0);

    // Select the FIR/interpolator source for both sensors.
    ireg::updateBits(device_, ireg::kBaseSys2 | 0x7B, 0x03, 0x02);
    ireg::updateBits(device_, ireg::kBaseSys1 | 0xA6, 3 << 5, 2 << 5);

    // Stream mode, 8 KiB FIFO, hires records for accel and gyro.
    spi_reg::write8(device_, reg::kFifoConfig0, (0b01 << 6) | 0b011111);
    spi_reg::write8(device_, reg::kFifoConfig3,
                    (1 << 0) | (1 << 1) | (1 << 2) | (1 << 3));
    spi_reg::write8(device_, reg::kGyroConfig,
                    (kGyroFullScale4000Dps << 4) | kOdr1600Code);
    spi_reg::write8(device_, reg::kAccelConfig,
                    (kAccelFullScale32G << 4) | kOdr1600Code);
    spi_reg::write8(device_, reg::kPowerManagement0, 0b11 | (0b11 << 2));
    return true;
}

size_t Icm45686Driver::read(ImuSample* out, size_t capacity) {
    if (!out || capacity == 0) return 0;
    if (!grid_.initialized()) resetTimebase();

    static uint8_t payload[kMaxRecordsPerRead * kFifoRecordBytes];
    size_t written = 0;

    while (written < capacity) {
        uint8_t count_bytes[2] = {};
        if (!spi_reg::readBurst(device_, reg::kFifoCount, count_bytes, 2)) break;

        bool invalid_count = false;
        size_t available = parseIcmFifoCount(count_bytes[0], count_bytes[1],
                                             &invalid_count);
        if (invalid_count && !count_warning_printed_) {
            count_warning_printed_ = true;
            std::printf("[icm] impossible FIFO count 0x%02X%02X; treating as empty\n",
                        count_bytes[1], count_bytes[0]);
        }

        if (available >= kFifoHighWater) {
            // Stream mode overwrote the oldest records. Anchor the backlog's
            // end at the current time; the grid clamps any backward move.
            ++overflow_count_;
            resync_pending_ = true;
            grid_.reanchor(time_sync::nowUtcNs(),
                           static_cast<int64_t>(available));
        }
        if (available <= 1) break;
        --available;  // leave one record so the FIFO never hits empty

        const size_t room = capacity - written;
        size_t to_read = available < kMaxRecordsPerRead ? available
                                                        : kMaxRecordsPerRead;
        if (to_read > room) to_read = room;
        const size_t bytes = to_read * kFifoRecordBytes;
        if (!spi_reg::readBurst(device_, reg::kFifoData, payload, bytes)) break;

        for (size_t offset = 0; offset + kFifoRecordBytes <= bytes;
             offset += kFifoRecordBytes) {
            FifoRecord record;
            std::memcpy(&record, payload + offset, sizeof(record));

            const bool has_gyro = (record.header & (1 << 5)) != 0;
            const bool has_accel = (record.header & (1 << 6)) != 0;
            ImuSample sample;
            bool valid = false;

            if (has_gyro && record.gyro[0] != kInvalidReading) {
                for (int axis = 0; axis < 3; ++axis) {
                    const int32_t raw =
                        (static_cast<int32_t>(record.gyro[axis]) << 4) |
                        (record.low_nibbles[axis] & 0x0F);
                    sample.gyro_dps[axis] = raw * kGyroDpsPerLsb;
                }
                valid = true;
            }
            if (has_accel && record.accel[0] != kInvalidReading) {
                for (int axis = 0; axis < 3; ++axis) {
                    const int32_t raw =
                        (static_cast<int32_t>(record.accel[axis]) << 4) |
                        ((record.low_nibbles[axis] & 0xF0) >> 4);
                    sample.accel_g[axis] = raw * kAccelGPerLsb;
                }
                valid = true;
            }
            if (record.temperature != 0x8000) {
                last_temp_c_ =
                    kTempBiasC +
                    static_cast<int16_t>(record.temperature) * kTempCPerLsb;
            }
            if (!valid) continue;

            sample.ts_ns = grid_.stamp();
            sample.temp_c = last_temp_c_;
            if (resync_pending_) {
                sample.flags |= kSampleFlagResync;
                resync_pending_ = false;
            }
            out[written++] = sample;
        }

        if (to_read < kMaxRecordsPerRead) break;
    }
    return written;
}

}  // namespace imu

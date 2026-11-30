#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

#include "audio/morse_decoder.h"
#include "imu/imu_driver.h"

// Binary session logging on microSD. The on-disk structures are a public
// compatibility contract; see docs/dataset-format.md. Files are packed,
// little-endian, and finalized with a footer carrying the record count.

namespace session_logger {

constexpr uint16_t kFormatVersion = 1;

#pragma pack(push, 1)
struct FileHeader {
    char magic[8];
    uint32_t header_size;
    uint32_t record_size;
    uint16_t format_version;
    uint16_t reserved0;
    int64_t start_ns;
    int64_t boundary_ns;
    uint32_t odr_hz;
    uint8_t time_base;  // 0 = monotonic, 1 = UTC epoch
    uint8_t reserved1[3];
    char imu_name[16];
    char clock_source[16];
    char fw_version[16];
};

struct RawRecord {
    uint32_t seq;
    int64_t ts_ns;
    float gyro_dps[3];
    float accel_g[3];
    float temp_c;
    uint8_t flags;
    uint8_t reserved[3];
};

struct FusedRecord {
    uint32_t seq;
    int64_t ts_ns;
    float quat[4];  // w, x, y, z
    uint8_t flags;
    uint8_t reserved[3];
};

struct FileFooter {
    char magic[8];
    uint64_t record_count;
};
#pragma pack(pop)
static_assert(sizeof(FileHeader) == 92, "FileHeader layout");
static_assert(sizeof(RawRecord) == 44, "RawRecord layout");
static_assert(sizeof(FusedRecord) == 32, "FusedRecord layout");
static_assert(sizeof(FileFooter) == 16, "FileFooter layout");

struct SdInfo {
    int slot = -1;
    bool iomux = false;
    int width = 0;
    int freq_khz = 0;
    int mount_attempt = 0;
    char name[12] = {};
    uint32_t serial = 0;
    uint64_t capacity_bytes = 0;
};

SdInfo sdInfo();
bool initSd();
bool setSdLink(int max_freq_khz, int width);
bool remountSd(int slot);
bool runSdPaceTest(uint32_t seconds, uint32_t queue_depth);
bool runSdWriteTest(uint32_t megabytes, uint32_t chunk_kb,
                    uint32_t queue_depth);

struct SessionConfig {
    std::string date;
    std::string run_id;
    std::string imu_name;
    std::string clock_source;
    std::string fw_version;
    uint32_t odr_hz = 1600;
    int64_t boundary_ns = 0;
    int64_t sample_period_ns = 0;
    int64_t measured_period_ns = 0;
    std::string rate_source = "unavailable (period measurement failed)";
    std::string calib_status = "zero:not-run";
    float calib_accel_bias_g[3] = {0.f, 0.f, 0.f};
    float calib_gyro_bias_dps[3] = {0.f, 0.f, 0.f};
};

std::string nextRunId();
bool beginSession(SessionConfig& config);
void writeSamples(const ImuSample* samples, size_t count);
void writeFused(int64_t ts_ns, const float quat[4], uint32_t flags);
bool sync();
void noteQueueDropped(uint32_t count);
void noteFifoDropped(uint32_t count);
void noteGridClamped(uint32_t count);
bool writeFailed();
uint32_t writeErrorCount();

struct SyncTimes {
    int64_t s_onset_ns = 0;
    int64_t s_ack_emit_ns = 0;
    int64_t e_onset_ns = 0;
    int64_t e_ack_emit_ns = 0;
};

void endSession(int64_t boundary_ns, const SyncTimes& sync_times,
                const morse::Stats& rx);

}  // namespace session_logger

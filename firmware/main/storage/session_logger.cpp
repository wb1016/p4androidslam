#include "session_logger.h"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <memory>
#include <mutex>
#include <new>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>
#include <vector>

#include "app_pins.h"
#include "driver/gpio.h"
#include "driver/sdmmc_host.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_vfs_fat.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "sd_pwr_ctrl_by_on_chip_ldo.h"
#include "sdmmc_cmd.h"
#include "sdkconfig.h"
#include "storage/sd_test_plan.h"
#include "sync/sntp_sync.h"
#include "sync/time_sync.h"

namespace session_logger {
namespace {

std::mutex s_mutex;
FILE* s_raw = nullptr;
FILE* s_fused = nullptr;
char s_directory[128] = {};
char s_meta_path[160] = {};
void* s_raw_buffer = nullptr;
void* s_fused_buffer = nullptr;
constexpr size_t kStdioBufferBytes = 32 * 1024;
constexpr size_t kBufferAlignment = 64;

uint32_t s_raw_sequence = 0;
uint32_t s_fused_sequence = 0;
uint32_t s_fallback_run = 0;
int64_t s_first_ts_ns = 0;
int64_t s_last_ts_ns = 0;

std::atomic<uint32_t> s_queue_dropped{0};
std::atomic<uint32_t> s_fifo_dropped{0};
std::atomic<uint32_t> s_grid_clamped{0};
std::atomic<int64_t> s_max_sync_ns{0};
std::atomic<bool> s_write_failed{false};
std::atomic<uint32_t> s_write_errors{0};

int64_t s_sample_period_ns = 0;
int64_t s_measured_period_ns = 0;
char s_rate_source[80] = "unavailable (period measurement failed)";
char s_imu_name[24] = {};
char s_clock_source[16] = {};
char s_fw_version[16] = {};
uint32_t s_odr_hz = 0;
char s_calib_status[48] = "zero:not-run";
float s_calib_accel_g[3] = {0.f, 0.f, 0.f};
float s_calib_gyro_dps[3] = {0.f, 0.f, 0.f};

SdInfo s_sd;
sd_pwr_ctrl_handle_t s_ldo = nullptr;
sdmmc_card_t* s_card = nullptr;
int s_sd_max_freq_khz = 4000;
int s_sd_width = 4;
constexpr int kMountAttempts = 3;
constexpr int kPowerSettleMs = 20;
constexpr int kCardDischargeMs = 2000;
constexpr uint64_t kBusLineMask =
    (1ULL << app_pins::kSdClk) | (1ULL << app_pins::kSdCmd) |
    (1ULL << app_pins::kSdD0) | (1ULL << app_pins::kSdD1) |
    (1ULL << app_pins::kSdD2) | (1ULL << app_pins::kSdD3);

void noteWriteFailure(const char* source) {
    s_write_errors.fetch_add(1, std::memory_order_relaxed);
    if (!s_write_failed.exchange(true)) {
        std::printf("[logger] write failed on %s (errno %d); ending the session\n",
                    source, errno);
    }
}

void jsonEscape(char* out, size_t capacity, const char* input) {
    if (!out || capacity == 0) return;
    size_t written = 0;
    for (const unsigned char* p =
             reinterpret_cast<const unsigned char*>(input ? input : "");
         *p; ++p) {
        if (*p == '"' || *p == '\\') {
            if (written + 2 >= capacity) break;
            out[written++] = '\\';
            out[written++] = static_cast<char>(*p);
        } else if (*p < 0x20) {
            if (written + 6 >= capacity) break;
            std::snprintf(out + written, capacity - written, "\\u%04x",
                          static_cast<unsigned>(*p));
            written += 6;
        } else {
            if (written + 1 >= capacity) break;
            out[written++] = static_cast<char>(*p);
        }
    }
    out[written] = '\0';
}

void fillHeader(FileHeader* header, const char* magic, uint32_t record_size,
                const SessionConfig& config, int64_t start_ns) {
    std::memset(header, 0, sizeof(*header));
    std::memcpy(header->magic, magic, 8);
    header->header_size = sizeof(FileHeader);
    header->record_size = record_size;
    header->format_version = kFormatVersion;
    header->start_ns = start_ns;
    header->boundary_ns = config.boundary_ns;
    header->odr_hz = config.odr_hz;
    header->time_base = time_sync::utcValid() ? 1 : 0;
    std::snprintf(header->imu_name, sizeof(header->imu_name), "%s",
                  config.imu_name.c_str());
    std::snprintf(header->clock_source, sizeof(header->clock_source), "%s",
                  config.clock_source.c_str());
    std::snprintf(header->fw_version, sizeof(header->fw_version), "%s",
                  config.fw_version.c_str());
}

bool writeFooter(FILE* file, uint32_t count) {
    FileFooter footer = {};
    std::memcpy(footer.magic, "P4END001", 8);
    footer.record_count = count;
    return std::fwrite(&footer, sizeof(footer), 1, file) == 1;
}

void coldStartCard() {
    gpio_config_t output = {};
    output.pin_bit_mask = kBusLineMask;
    output.mode = GPIO_MODE_OUTPUT;
    gpio_config(&output);
    for (int pin : {app_pins::kSdClk, app_pins::kSdCmd, app_pins::kSdD0,
                    app_pins::kSdD1, app_pins::kSdD2, app_pins::kSdD3}) {
        gpio_set_level(static_cast<gpio_num_t>(pin), 0);
    }
    gpio_set_level(static_cast<gpio_num_t>(app_pins::kSdPowerEnable),
                   app_pins::kSdPowerOffLevel);
    vTaskDelay(pdMS_TO_TICKS(kCardDischargeMs));

    gpio_config_t input = {};
    input.pin_bit_mask = kBusLineMask;
    input.mode = GPIO_MODE_INPUT;
    gpio_config(&input);
    gpio_set_level(static_cast<gpio_num_t>(app_pins::kSdPowerEnable),
                   app_pins::kSdPowerOnLevel);
    vTaskDelay(pdMS_TO_TICKS(kPowerSettleMs));
}

const char* slotLabel(int slot) {
    return slot == SDMMC_HOST_SLOT_0 ? "slot0/IOMUX" : "slot1/matrix";
}

void ensureLdo() {
    if (s_ldo) return;
    sd_pwr_ctrl_ldo_config_t config = {};
    config.ldo_chan_id = app_pins::kSdLdoChannel;
    if (sd_pwr_ctrl_new_on_chip_ldo(&config, &s_ldo) != ESP_OK) {
        s_ldo = nullptr;
        std::printf("[sd] warning: could not acquire the SD I/O LDO\n");
    } else {
        std::printf("[sd] SD I/O LDO channel %d acquired\n",
                    app_pins::kSdLdoChannel);
    }
}

bool mountSlot(int slot, const char* label) {
    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.slot = slot;
    host.pwr_ctrl_handle = s_ldo;
    host.max_freq_khz = s_sd_max_freq_khz;

    sdmmc_slot_config_t slot_config = SDMMC_SLOT_CONFIG_DEFAULT();
    slot_config.clk = static_cast<gpio_num_t>(app_pins::kSdClk);
    slot_config.cmd = static_cast<gpio_num_t>(app_pins::kSdCmd);
    slot_config.d0 = static_cast<gpio_num_t>(app_pins::kSdD0);
    slot_config.d1 = static_cast<gpio_num_t>(app_pins::kSdD1);
    slot_config.d2 = static_cast<gpio_num_t>(app_pins::kSdD2);
    slot_config.d3 = static_cast<gpio_num_t>(app_pins::kSdD3);
    slot_config.width = s_sd_width;
    slot_config.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;

    esp_vfs_fat_sdmmc_mount_config_t mount_config = {};
    mount_config.max_files = 4;
    mount_config.allocation_unit_size = 0;

    for (int attempt = 1; attempt <= kMountAttempts; ++attempt) {
        std::printf("[sd] %s attempt %d/%d\n", label, attempt, kMountAttempts);
        coldStartCard();
        sdmmc_card_t* card = nullptr;
        const esp_err_t error =
            esp_vfs_fat_sdmmc_mount("/sdcard", &host, &slot_config,
                                    &mount_config, &card);
        if (error == ESP_OK) {
            sdmmc_card_print_info(stdout, card);
            s_sd.slot = slot;
            s_sd.iomux = slot == SDMMC_HOST_SLOT_0;
            s_sd.width = 1 << card->log_bus_width;
            s_sd.freq_khz = card->real_freq_khz;
            s_sd.mount_attempt = attempt;
            std::snprintf(s_sd.name, sizeof(s_sd.name), "%s", card->cid.name);
            s_sd.serial = card->cid.serial;
            s_sd.capacity_bytes =
                static_cast<uint64_t>(card->csd.capacity) * card->csd.sector_size;
            s_card = card;
            return true;
        }
        std::printf("[sd] mount %d/%d failed: %s (0x%x)\n", attempt,
                    kMountAttempts, esp_err_to_name(error), error);
    }
    return false;
}

bool trySlot(int slot, bool quiet) {
    ensureLdo();
    const char* label = slotLabel(slot);
    if (!mountSlot(slot, label)) {
        if (!quiet) std::printf("[sd] %s did not mount\n", label);
        return false;
    }
    std::printf("[sd] mounted %s, %d-bit, %d kHz, attempt %d/%d, card %s #%lu\n",
                label, s_sd.width, s_sd.freq_khz, s_sd.mount_attempt,
                kMountAttempts, s_sd.name, static_cast<unsigned long>(s_sd.serial));
#if CONFIG_RECORDER_WIFI_ENABLED
    if (!s_sd.iomux) {
        std::printf("[sd] warning: C6 SDIO needs slot 1, but the card is there\n");
    }
#endif
    return true;
}

}  // namespace

SdInfo sdInfo() { return s_sd; }
bool writeFailed() { return s_write_failed.load(std::memory_order_relaxed); }
uint32_t writeErrorCount() {
    return s_write_errors.load(std::memory_order_relaxed);
}

bool initSd() {
    gpio_config_t power = {};
    power.pin_bit_mask = 1ULL << app_pins::kSdPowerEnable;
    power.mode = GPIO_MODE_OUTPUT;
    gpio_config(&power);
    gpio_set_level(static_cast<gpio_num_t>(app_pins::kSdPowerEnable),
                   app_pins::kSdPowerOnLevel);
    vTaskDelay(pdMS_TO_TICKS(kPowerSettleMs));
    std::printf("[sd] card rail on (GPIO%d low)\n", app_pins::kSdPowerEnable);

#if CONFIG_RECORDER_WIFI_ENABLED
    if (trySlot(SDMMC_HOST_SLOT_0, false)) return true;
    std::printf("[sd] slot0 did not mount; trying slot1\n");
    if (trySlot(SDMMC_HOST_SLOT_1, false)) return true;
#else
    if (trySlot(SDMMC_HOST_SLOT_1, false)) return true;
    std::printf("[sd] slot1 did not mount; trying slot0\n");
    if (trySlot(SDMMC_HOST_SLOT_0, false)) return true;
#endif
    std::printf("[sd] no card mounted\n");
    return false;
}

bool remountSd(int slot) {
    if (slot != SDMMC_HOST_SLOT_0 && slot != SDMMC_HOST_SLOT_1) {
        std::printf("[sd] slot must be 0 or 1\n");
        return false;
    }
    {
        std::lock_guard<std::mutex> lock(s_mutex);
        if (s_raw || s_fused) {
            std::printf("[sd] remount refused while session files are open\n");
            return false;
        }
    }
    if (s_card) {
        const esp_err_t error = esp_vfs_fat_sdcard_unmount("/sdcard", s_card);
        if (error != ESP_OK) {
            std::printf("[sd] unmount failed: %s\n", esp_err_to_name(error));
        }
        s_card = nullptr;
    }
    s_sd = SdInfo{};
    std::printf("[sd] remounting %s\n", slotLabel(slot));
    return trySlot(slot, false);
}

bool setSdLink(int max_freq_khz, int width) {
    if (max_freq_khz < 100 || max_freq_khz > 40000) {
        std::printf("[sd] frequency must be 100..40000 kHz\n");
        return false;
    }
    if (width != 1 && width != 4) {
        std::printf("[sd] width must be 1 or 4\n");
        return false;
    }
    s_sd_max_freq_khz = max_freq_khz;
    s_sd_width = width;
    const int slot = s_sd.slot >= 0 ? s_sd.slot : SDMMC_HOST_SLOT_0;
    std::printf("[sd] link set to %d kHz, %d-bit; remounting\n", max_freq_khz,
                width);
    return remountSd(slot);
}

std::string nextRunId() {
    uint32_t run = 0;
    nvs_handle_t handle;
    if (nvs_open("session", NVS_READWRITE, &handle) == ESP_OK) {
        nvs_get_u32(handle, "run", &run);
        ++run;
        nvs_set_u32(handle, "run", run);
        nvs_commit(handle);
        nvs_close(handle);
    } else {
        run = ++s_fallback_run;
        std::printf("[logger] NVS unavailable; using fallback run counter\n");
    }
    char text[16];
    std::snprintf(text, sizeof(text), "run%03u", static_cast<unsigned>(run));
    return text;
}

bool beginSession(SessionConfig& config) {
    std::lock_guard<std::mutex> lock(s_mutex);
    for (int attempt = 0;; ++attempt) {
        std::snprintf(s_directory, sizeof(s_directory), "/sdcard/%s_%s_%s",
                      config.date.c_str(), config.run_id.c_str(),
                      config.imu_name.c_str());
        if (mkdir(s_directory, 0775) == 0) break;
        if (errno != EEXIST || attempt >= 1000) {
            std::printf("[logger] cannot create %s (%d)\n", s_directory, errno);
            return false;
        }
        config.run_id = nextRunId();
    }

    s_raw_sequence = 0;
    s_fused_sequence = 0;
    s_first_ts_ns = 0;
    s_last_ts_ns = 0;
    s_queue_dropped.store(0);
    s_fifo_dropped.store(0);
    s_grid_clamped.store(0);
    s_max_sync_ns.store(0);
    s_write_failed.store(false);
    s_write_errors.store(0);
    s_sample_period_ns = config.sample_period_ns;
    s_measured_period_ns = config.measured_period_ns;
    std::snprintf(s_rate_source, sizeof(s_rate_source), "%s",
                  config.rate_source.c_str());
    std::snprintf(s_imu_name, sizeof(s_imu_name), "%s", config.imu_name.c_str());
    std::snprintf(s_clock_source, sizeof(s_clock_source), "%s",
                  config.clock_source.c_str());
    std::snprintf(s_fw_version, sizeof(s_fw_version), "%s",
                  config.fw_version.c_str());
    s_odr_hz = config.odr_hz;
    std::snprintf(s_calib_status, sizeof(s_calib_status), "%s",
                  config.calib_status.c_str());
    for (int axis = 0; axis < 3; ++axis) {
        s_calib_accel_g[axis] = config.calib_accel_bias_g[axis];
        s_calib_gyro_dps[axis] = config.calib_gyro_bias_dps[axis];
    }

    const int64_t start_ns = time_sync::nowUtcNs();
    char path[160];
    FileHeader header;

    std::snprintf(path, sizeof(path), "%s/imu_raw.bin", s_directory);
    s_raw = std::fopen(path, "wb");
    if (!s_raw) {
        std::printf("[logger] cannot create %s (%d)\n", path, errno);
        rmdir(s_directory);
        return false;
    }
    s_raw_buffer = heap_caps_aligned_alloc(
        kBufferAlignment, kStdioBufferBytes,
        MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
    setvbuf(s_raw, static_cast<char*>(s_raw_buffer), _IOFBF,
            kStdioBufferBytes);
    fillHeader(&header, "P4RAW001", sizeof(RawRecord), config, start_ns);
    std::fwrite(&header, sizeof(header), 1, s_raw);

    std::snprintf(path, sizeof(path), "%s/vqf_fused.bin", s_directory);
    s_fused = std::fopen(path, "wb");
    if (!s_fused) {
        std::printf("[logger] cannot create %s (%d)\n", path, errno);
        std::fclose(s_raw);
        s_raw = nullptr;
        if (s_raw_buffer) {
            heap_caps_free(s_raw_buffer);
            s_raw_buffer = nullptr;
        }
        std::snprintf(path, sizeof(path), "%s/imu_raw.bin", s_directory);
        remove(path);
        rmdir(s_directory);
        return false;
    }
    s_fused_buffer = heap_caps_aligned_alloc(
        kBufferAlignment, kStdioBufferBytes,
        MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
    setvbuf(s_fused, static_cast<char*>(s_fused_buffer), _IOFBF,
            kStdioBufferBytes);
    fillHeader(&header, "P4VQF001", sizeof(FusedRecord), config, start_ns);
    std::fwrite(&header, sizeof(header), 1, s_fused);

    std::snprintf(s_meta_path, sizeof(s_meta_path), "%s/meta.json",
                  s_directory);
    std::printf("[logger] session directory %s\n", s_directory);
    return true;
}

void writeSamples(const ImuSample* samples, size_t count) {
    std::lock_guard<std::mutex> lock(s_mutex);
    if (!s_raw) return;
    for (size_t i = 0; i < count; ++i) {
        RawRecord record = {};
        record.seq = s_raw_sequence++;
        record.ts_ns = samples[i].ts_ns;
        std::memcpy(record.gyro_dps, samples[i].gyro_dps,
                    sizeof(record.gyro_dps));
        std::memcpy(record.accel_g, samples[i].accel_g,
                    sizeof(record.accel_g));
        record.temp_c = samples[i].temp_c;
        record.flags = static_cast<uint8_t>(samples[i].flags);
        if (std::fwrite(&record, sizeof(record), 1, s_raw) != 1) {
            noteWriteFailure("imu_raw.bin");
        }
        if (s_first_ts_ns == 0) s_first_ts_ns = record.ts_ns;
        s_last_ts_ns = record.ts_ns;
    }
}

void writeFused(int64_t ts_ns, const float quat[4], uint32_t flags) {
    std::lock_guard<std::mutex> lock(s_mutex);
    if (!s_fused) return;
    FusedRecord record = {};
    record.seq = s_fused_sequence++;
    record.ts_ns = ts_ns;
    std::memcpy(record.quat, quat, sizeof(record.quat));
    record.flags = static_cast<uint8_t>(flags);
    if (std::fwrite(&record, sizeof(record), 1, s_fused) != 1) {
        noteWriteFailure("vqf_fused.bin");
    }
}

bool sync() {
    const int64_t started_ns = time_sync::nowMonoNs();
    bool ok = true;
    {
        std::lock_guard<std::mutex> lock(s_mutex);
        if (s_raw) {
            std::fflush(s_raw);
            if (fsync(fileno(s_raw)) != 0) ok = false;
        }
        if (s_fused) {
            std::fflush(s_fused);
            if (fsync(fileno(s_fused)) != 0) ok = false;
        }
    }
    const int64_t elapsed = time_sync::nowMonoNs() - started_ns;
    int64_t previous = s_max_sync_ns.load(std::memory_order_relaxed);
    while (elapsed > previous &&
           !s_max_sync_ns.compare_exchange_weak(previous, elapsed)) {
    }
    if (!ok) noteWriteFailure("flush/sync");
    return ok;
}

void noteQueueDropped(uint32_t count) {
    s_queue_dropped.fetch_add(count, std::memory_order_relaxed);
}
void noteFifoDropped(uint32_t count) {
    s_fifo_dropped.fetch_add(count, std::memory_order_relaxed);
}
void noteGridClamped(uint32_t count) {
    s_grid_clamped.fetch_add(count, std::memory_order_relaxed);
}

bool runSdPaceTest(uint32_t seconds, uint32_t queue_depth) {
    {
        std::lock_guard<std::mutex> lock(s_mutex);
        if (s_raw || s_fused) {
            std::printf("[sdsession] session files are open\n");
            return false;
        }
    }
    if (seconds == 0 || seconds > 600) {
        std::printf("[sdsession] seconds must be 1..600\n");
        return false;
    }
    if (s_sd.slot < 0) {
        std::printf("[sdsession] no card mounted\n");
        return false;
    }

    constexpr uint32_t kOdr = sd_test::kOdrHz;
    constexpr uint32_t kBatch = 16;
    const uint32_t batches = seconds * (kOdr / kBatch);
    const char* raw_path = "/sdcard/sdtest_raw.bin";
    const char* fused_path = "/sdcard/sdtest_fused.bin";

    FILE* raw = std::fopen(raw_path, "wb");
    FILE* fused = std::fopen(fused_path, "wb");
    if (!raw || !fused) {
        std::printf("[sdsession] cannot create test files (%d)\n", errno);
        if (raw) std::fclose(raw);
        if (fused) std::fclose(fused);
        return false;
    }
    void* raw_buffer = heap_caps_aligned_alloc(
        kBufferAlignment, kStdioBufferBytes,
        MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
    void* fused_buffer = heap_caps_aligned_alloc(
        kBufferAlignment, kStdioBufferBytes,
        MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
    if (!raw_buffer || !fused_buffer) {
        if (raw_buffer) heap_caps_free(raw_buffer);
        if (fused_buffer) heap_caps_free(fused_buffer);
        std::fclose(raw);
        std::fclose(fused);
        return false;
    }
    setvbuf(raw, static_cast<char*>(raw_buffer), _IOFBF, kStdioBufferBytes);
    setvbuf(fused, static_cast<char*>(fused_buffer), _IOFBF,
            kStdioBufferBytes);

    uint32_t raw_count = 0;
    uint32_t fused_count = 0;
    uint32_t worst_write_us = 0;
    uint32_t sync_calls = 0;
    uint32_t worst_sync_us = 0;
    uint64_t sync_total_us = 0;
    bool ok = true;
    const int64_t started_us = esp_timer_get_time();

    for (uint32_t batch = 0; batch < batches && ok; ++batch) {
        for (uint32_t i = 0; i < kBatch; ++i) {
            RawRecord raw_record = {};
            raw_record.seq = raw_count++;
            raw_record.ts_ns =
                static_cast<int64_t>(raw_count) * sd_test::kSamplePeriodNs;
            raw_record.gyro_dps[0] = 0.1f;
            raw_record.accel_g[2] = 1.0f;
            const int64_t write_start = esp_timer_get_time();
            const size_t wrote = std::fwrite(&raw_record, sizeof(raw_record), 1,
                                             raw);
            const uint32_t write_us =
                static_cast<uint32_t>(esp_timer_get_time() - write_start);
            if (write_us > worst_write_us) worst_write_us = write_us;
            if (wrote != 1) {
                std::printf("[sdsession] raw write failed at %lu\n",
                            static_cast<unsigned long>(raw_record.seq));
                ok = false;
                break;
            }

            FusedRecord fused_record = {};
            fused_record.seq = fused_count++;
            fused_record.ts_ns =
                static_cast<int64_t>(fused_count) * sd_test::kSamplePeriodNs;
            fused_record.quat[0] = 1.0f;
            const int64_t fused_start = esp_timer_get_time();
            const size_t fused_wrote =
                std::fwrite(&fused_record, sizeof(fused_record), 1, fused);
            const uint32_t fused_us =
                static_cast<uint32_t>(esp_timer_get_time() - fused_start);
            if (fused_us > worst_write_us) worst_write_us = fused_us;
            if (fused_wrote != 1) {
                std::printf("[sdsession] fused write failed at %lu\n",
                            static_cast<unsigned long>(fused_record.seq));
                ok = false;
                break;
            }
        }
        if (!ok) break;
        if ((batch + 1) % (2 * (kOdr / kBatch)) == 0) {
            const int64_t sync_start = esp_timer_get_time();
            const bool synced = std::fflush(raw) == 0 && fsync(fileno(raw)) == 0 &&
                                std::fflush(fused) == 0 &&
                                fsync(fileno(fused)) == 0;
            const uint32_t sync_us =
                static_cast<uint32_t>(esp_timer_get_time() - sync_start);
            sync_total_us += sync_us;
            ++sync_calls;
            if (sync_us > worst_sync_us) worst_sync_us = sync_us;
            if (!synced) {
                std::printf("[sdsession] sync failed\n");
                ok = false;
                break;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(1000 * kBatch / kOdr));
    }
    if (ok) {
        const int64_t sync_start = esp_timer_get_time();
        const bool synced = std::fflush(raw) == 0 && fsync(fileno(raw)) == 0 &&
                            std::fflush(fused) == 0 && fsync(fileno(fused)) == 0;
        const uint32_t sync_us =
            static_cast<uint32_t>(esp_timer_get_time() - sync_start);
        sync_total_us += sync_us;
        ++sync_calls;
        if (sync_us > worst_sync_us) worst_sync_us = sync_us;
        ok = synced;
    }
    std::fclose(raw);
    std::fclose(fused);
    heap_caps_free(raw_buffer);
    heap_caps_free(fused_buffer);

    bool verified = false;
    if (ok) {
        FILE* reader = std::fopen(raw_path, "rb");
        if (reader) {
            const uint32_t probes[] = {0, raw_count / 3, (2 * raw_count) / 3,
                                       raw_count ? raw_count - 1 : 0};
            verified = true;
            for (uint32_t probe : probes) {
                RawRecord record = {};
                if (fseek(reader, static_cast<long>(probe) *
                                      static_cast<long>(sizeof(RawRecord)),
                          SEEK_SET) != 0 ||
                    std::fread(&record, sizeof(record), 1, reader) != 1 ||
                    record.seq != probe) {
                    verified = false;
                    break;
                }
            }
            std::fclose(reader);
        }
        ok = verified;
    }
    remove(raw_path);
    remove(fused_path);

    const int64_t elapsed_us = esp_timer_get_time() - started_us;
    const double megabytes =
        (static_cast<double>(raw_count) * sizeof(RawRecord) +
         static_cast<double>(fused_count) * sizeof(FusedRecord)) /
        1e6;
    const uint32_t queue_window_ms =
        static_cast<uint32_t>(static_cast<uint64_t>(queue_depth) * 625 / 1000);
    std::printf("[sdsession] %.2f s, %lu raw + %lu fused records, %.2f MB\n",
                elapsed_us / 1e6, static_cast<unsigned long>(raw_count),
                static_cast<unsigned long>(fused_count), megabytes);
    std::printf("[sdsession] worst write %.2f ms; sync %lu calls, mean %.2f ms, "
                "max %.2f ms\n",
                worst_write_us / 1000.0,
                static_cast<unsigned long>(sync_calls),
                sync_calls ? (sync_total_us / sync_calls) / 1000.0 : 0.0,
                worst_sync_us / 1000.0);
    std::printf("[sdsession] spot check %s; queue window %lu ms\n",
                verified ? "ok" : "failed",
                static_cast<unsigned long>(queue_window_ms));
    std::printf("[sdsession] %s\n", ok ? "PASS" : "FAIL");
    return ok;
}

bool runSdWriteTest(uint32_t megabytes, uint32_t chunk_kb,
                    uint32_t queue_depth) {
    {
        std::lock_guard<std::mutex> lock(s_mutex);
        if (s_raw || s_fused) {
            std::printf("[sdtest] session files are open\n");
            return false;
        }
    }
    sd_test::Plan plan;
    if (const char* reason = sd_test::makePlan(megabytes, chunk_kb, &plan)) {
        std::printf("[sdtest] %s\n", reason);
        return false;
    }

    uint64_t total_bytes = 0;
    uint64_t free_bytes = 0;
    if (esp_vfs_fat_info("/sdcard", &total_bytes, &free_bytes) == ESP_OK) {
        if (free_bytes <
            static_cast<uint64_t>(plan.megabytes) * 1024 * 1024 + (16ULL << 20)) {
            std::printf("[sdtest] not enough free space\n");
            return false;
        }
    }

    std::vector<uint32_t> latencies(plan.chunk_count, 0);
    std::unique_ptr<uint8_t[]> buffer(
        new (std::nothrow) uint8_t[plan.chunk_bytes]);
    if (!buffer) return false;
    uint32_t* words = reinterpret_cast<uint32_t*>(buffer.get());
    const uint32_t words_per_chunk = plan.chunk_bytes / 4;

    const auto fill = [&](uint32_t chunk) {
        const uint32_t seed = 0x9E3779B9u * (chunk + 1);
        for (uint32_t i = 0; i < words_per_chunk; ++i) words[i] = i ^ seed;
    };
    const auto matches = [&](uint32_t chunk) {
        const uint32_t seed = 0x9E3779B9u * (chunk + 1);
        for (uint32_t i = 0; i < words_per_chunk; ++i) {
            if (words[i] != (i ^ seed)) return false;
        }
        return true;
    };

    FILE* file = std::fopen("/sdcard/sdtest.bin", "wb");
    if (!file) {
        std::printf("[sdtest] cannot create the test file\n");
        return false;
    }
    setvbuf(file, nullptr, _IOFBF,
            plan.chunk_bytes < 32768 ? plan.chunk_bytes : 32768);

    bool ok = true;
    uint64_t write_us = 0;
    uint32_t completed = 0;
    uint32_t worst_us = 0;
    uint32_t worst_chunk = 0;
    for (uint32_t chunk = 0; chunk < plan.chunk_count; ++chunk) {
        fill(chunk);
        const int64_t start = esp_timer_get_time();
        const size_t wrote =
            std::fwrite(buffer.get(), 1, plan.chunk_bytes, file);
        const uint32_t took =
            static_cast<uint32_t>(esp_timer_get_time() - start);
        write_us += took;
        latencies[chunk] = took;
        if (took > worst_us) {
            worst_us = took;
            worst_chunk = chunk;
        }
        if (wrote != plan.chunk_bytes) {
            std::printf("[sdtest] write failed at chunk %lu\n",
                        static_cast<unsigned long>(chunk + 1));
            ok = false;
            break;
        }
        ++completed;
        if ((chunk + 1) % 128 == 0) {
            std::printf("[sdtest] %lu/%lu chunks\n",
                        static_cast<unsigned long>(chunk + 1),
                        static_cast<unsigned long>(plan.chunk_count));
        }
        if ((chunk + 1) % 32 == 0) {
            if (std::fflush(file) != 0 || fsync(fileno(file)) != 0) {
                ok = false;
                break;
            }
        }
    }
    std::fclose(file);

    bool verified = false;
    if (ok) {
        FILE* reader = std::fopen("/sdcard/sdtest.bin", "rb");
        if (reader) {
            verified = true;
            for (uint32_t chunk = 0; chunk < plan.chunk_count; ++chunk) {
                if (std::fread(buffer.get(), 1, plan.chunk_bytes, reader) !=
                        plan.chunk_bytes ||
                    !matches(chunk)) {
                    verified = false;
                    break;
                }
            }
            std::fclose(reader);
        }
        ok = verified;
    }
    remove("/sdcard/sdtest.bin");

    std::sort(latencies.begin(), latencies.begin() + completed);
    const uint32_t p50 = sd_test::percentileUs(latencies.data(), completed, 50);
    const uint32_t p99 = sd_test::percentileUs(latencies.data(), completed, 99);
    const uint32_t worst = sd_test::percentileUs(latencies.data(), completed, 100);
    const double throughput =
        write_us > 0
            ? static_cast<double>(completed) * plan.chunk_bytes / write_us
            : 0.0;
    const double load =
        throughput > 0
            ? 100.0 * static_cast<double>(sd_test::kSessionBytesPerSecond) /
                  (throughput * 1e6)
            : 0.0;
    const uint32_t queue_window_ms =
        static_cast<uint32_t>(static_cast<uint64_t>(queue_depth) * 625 / 1000);
    std::printf("[sdtest] %.2f MB, p50 %.2f ms, p99 %.2f ms, max %.2f ms "
                "(chunk %lu)\n",
                static_cast<double>(completed) * plan.chunk_bytes / 1e6,
                p50 / 1000.0, p99 / 1000.0, worst / 1000.0,
                static_cast<unsigned long>(worst_chunk + 1));
    std::printf("[sdtest] read-back %s; session load %.2f%%; queue window %lu ms\n",
                verified ? "verified" : "failed", load,
                static_cast<unsigned long>(queue_window_ms));
    std::printf("[sdtest] %s\n", ok ? "PASS" : "FAIL");
    return ok;
}

void endSession(int64_t boundary_ns, const SyncTimes& sync_times,
                const morse::Stats& rx) {
    std::lock_guard<std::mutex> lock(s_mutex);
    bool footers_ok = true;
    if (s_raw) {
        footers_ok = writeFooter(s_raw, s_raw_sequence) && footers_ok;
        footers_ok = std::fflush(s_raw) == 0 && footers_ok;
        footers_ok = fsync(fileno(s_raw)) == 0 && footers_ok;
        std::fclose(s_raw);
        s_raw = nullptr;
    }
    if (s_raw_buffer) {
        heap_caps_free(s_raw_buffer);
        s_raw_buffer = nullptr;
    }
    if (s_fused) {
        footers_ok = writeFooter(s_fused, s_fused_sequence) && footers_ok;
        footers_ok = std::fflush(s_fused) == 0 && footers_ok;
        footers_ok = fsync(fileno(s_fused)) == 0 && footers_ok;
        std::fclose(s_fused);
        s_fused = nullptr;
    }
    if (s_fused_buffer) {
        heap_caps_free(s_fused_buffer);
        s_fused_buffer = nullptr;
    }
    if (!footers_ok) noteWriteFailure("footer");

    const double measured_hz =
        s_measured_period_ns > 0 ? 1e9 / static_cast<double>(s_measured_period_ns)
                                 : 0.0;
    FILE* meta = std::fopen(s_meta_path, "w");
    if (!meta) {
        std::printf("[logger] cannot write %s (%d)\n", s_meta_path, errno);
        return;
    }

    const bool calibration_applied =
        !(s_calib_accel_g[0] == 0.f && s_calib_accel_g[1] == 0.f &&
          s_calib_accel_g[2] == 0.f && s_calib_gyro_dps[0] == 0.f &&
          s_calib_gyro_dps[1] == 0.f && s_calib_gyro_dps[2] == 0.f);
    const sntp_sync::Status ntp = sntp_sync::status();
    char ntp_state[96], ntp_detail[192], ntp_ssid[96], ntp_ip[32],
        ntp_server[128];
    jsonEscape(ntp_state, sizeof(ntp_state), ntp.state);
    jsonEscape(ntp_detail, sizeof(ntp_detail), ntp.detail);
    jsonEscape(ntp_ssid, sizeof(ntp_ssid), ntp.ssid);
    jsonEscape(ntp_ip, sizeof(ntp_ip), ntp.ip);
    jsonEscape(ntp_server, sizeof(ntp_server), ntp.server);

    std::fprintf(
        meta,
        "{\n"
        "  \"format\": \"imu_raw.bin-v%u\",\n"
        "  \"fused_format\": \"vqf_fused.bin-v%u\",\n"
        "  \"fw_version\": \"%s\",\n"
        "  \"imu\": \"%s\",\n"
        "  \"clock_source\": \"%s\",\n"
        "  \"sd\": {\"slot\": %d, \"bus\": \"%s\", \"width\": %d, "
        "\"freq_khz\": %d, \"mount_attempt\": %d, \"card\": \"%s\", "
        "\"serial\": %lu, \"capacity_bytes\": %llu},\n"
        "  \"calibration\": {\n"
        "    \"status\": \"%s\",\n"
        "    \"applied\": %s,\n"
        "    \"accel_bias_g\": [%.6f, %.6f, %.6f],\n"
        "    \"gyro_bias_dps\": [%.6f, %.6f, %.6f]\n"
        "  },\n"
        "  \"odr_hz\": %lu,\n"
        "  \"measured_rate_hz\": %.3f,\n"
        "  \"rate_source\": \"%s\",\n"
        "  \"sample_period_ns\": %lld,\n"
        "  \"measured_period_ns\": %lld,\n"
        "  \"grid_span_ns\": %lld,\n"
        "  \"time_base\": \"%s\",\n"
        "  \"ntp\": {\n"
        "    \"state\": \"%s\",\n"
        "    \"detail\": \"%s\",\n"
        "    \"enabled\": %s,\n"
        "    \"wifi_connected\": %s,\n"
        "    \"synced\": %s,\n"
        "    \"utc_valid\": %s,\n"
        "    \"ssid\": \"%s\",\n"
        "    \"ip\": \"%s\",\n"
        "    \"server\": \"%s\",\n"
        "    \"offset_ns\": %lld,\n"
        "    \"rtt_ns\": %lld,\n"
        "    \"samples\": %lu,\n"
        "    \"attempts\": %lu,\n"
        "    \"failures\": %lu,\n"
        "    \"last_sync_utc_ns\": %lld\n"
        "  },\n"
        "  \"start_boundary_ns\": %lld,\n"
        "  \"s_onset_ns\": %lld,\n"
        "  \"s_ack_emit_ns\": %lld,\n"
        "  \"e_onset_ns\": %lld,\n"
        "  \"e_ack_emit_ns\": %lld,\n"
        "  \"raw_records\": %lu,\n"
        "  \"fused_records\": %lu,\n"
        "  \"queue_dropped\": %lu,\n"
        "  \"fifo_overflows\": %lu,\n"
        "  \"grid_backward_clamped\": %lu,\n"
        "  \"write_failed\": %s,\n"
        "  \"write_errors\": %lu,\n"
        "  \"max_sync_ms\": %.1f,\n"
        "  \"morse_rx\": {\n"
        "    \"blocks\": %lu,\n"
        "    \"blocks_muted\": %lu,\n"
        "    \"elements\": %lu,\n"
        "    \"letters\": %lu,\n"
        "    \"messages\": %lu,\n"
        "    \"edges\": %lu,\n"
        "    \"peak_amp\": %.0f,\n"
        "    \"abort\": {\"votes\": %lu, \"noise\": %lu, \"symbols\": %lu, "
        "\"letter\": %lu, \"unconfirmed\": %lu, \"mismatch\": %lu}\n"
        "  },\n"
        "  \"finalized\": true\n"
        "}\n",
        static_cast<unsigned>(kFormatVersion),
        static_cast<unsigned>(kFormatVersion), s_fw_version, s_imu_name,
        s_clock_source, s_sd.slot, s_sd.iomux ? "iomux" : "matrix", s_sd.width,
        s_sd.freq_khz, s_sd.mount_attempt, s_sd.name,
        static_cast<unsigned long>(s_sd.serial),
        static_cast<unsigned long long>(s_sd.capacity_bytes), s_calib_status,
        calibration_applied ? "true" : "false", s_calib_accel_g[0],
        s_calib_accel_g[1], s_calib_accel_g[2], s_calib_gyro_dps[0],
        s_calib_gyro_dps[1], s_calib_gyro_dps[2],
        static_cast<unsigned long>(s_odr_hz), measured_hz, s_rate_source,
        static_cast<long long>(s_sample_period_ns),
        static_cast<long long>(s_measured_period_ns),
        static_cast<long long>(s_last_ts_ns - s_first_ts_ns),
        time_sync::utcValid() ? "utc" : "monotonic", ntp_state, ntp_detail,
        ntp.enabled ? "true" : "false", ntp.wifi_connected ? "true" : "false",
        ntp.synced ? "true" : "false",
        time_sync::utcValid() ? "true" : "false", ntp_ssid, ntp_ip,
        ntp_server, static_cast<long long>(ntp.offset_ns),
        static_cast<long long>(ntp.rtt_ns),
        static_cast<unsigned long>(ntp.samples),
        static_cast<unsigned long>(ntp.attempts),
        static_cast<unsigned long>(ntp.failures),
        static_cast<long long>(ntp.last_sync_utc_ns),
        static_cast<long long>(boundary_ns),
        static_cast<long long>(sync_times.s_onset_ns),
        static_cast<long long>(sync_times.s_ack_emit_ns),
        static_cast<long long>(sync_times.e_onset_ns),
        static_cast<long long>(sync_times.e_ack_emit_ns),
        static_cast<unsigned long>(s_raw_sequence),
        static_cast<unsigned long>(s_fused_sequence),
        static_cast<unsigned long>(s_queue_dropped.load()),
        static_cast<unsigned long>(s_fifo_dropped.load()),
        static_cast<unsigned long>(s_grid_clamped.load()),
        s_write_failed.load() ? "true" : "false",
        static_cast<unsigned long>(s_write_errors.load()),
        s_max_sync_ns.load() / 1e6,
        static_cast<unsigned long>(rx.blocks),
        static_cast<unsigned long>(rx.blocks_muted),
        static_cast<unsigned long>(rx.elements),
        static_cast<unsigned long>(rx.letters),
        static_cast<unsigned long>(rx.messages),
        static_cast<unsigned long>(rx.edges),
        static_cast<double>(rx.peak_amp),
        static_cast<unsigned long>(rx.abort_votes),
        static_cast<unsigned long>(rx.abort_noise),
        static_cast<unsigned long>(rx.abort_symbols),
        static_cast<unsigned long>(rx.abort_letter),
        static_cast<unsigned long>(rx.abort_unconfirmed),
        static_cast<unsigned long>(rx.abort_mismatch));
    std::fflush(meta);
    fsync(fileno(meta));
    std::fclose(meta);
}

}  // namespace session_logger

#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "app_pins.h"
#include "audio/audio_sync.h"
#include "esp_console.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "imu/imu_bus.h"
#include "imu/imu_calibration.h"
#include "imu/imu_clock.h"
#include "imu/imu_detect.h"
#include "imu/imu_driver.h"
#include "nvs_flash.h"
#include "sdkconfig.h"
#include "storage/session_logger.h"
#include "sync/sntp_sync.h"
#include "sync/time_sync.h"
#include "vqf_timestamped.h"

extern "C" void app_main(void);

namespace {

constexpr const char* kFirmwareVersion = "0.1.0";

constexpr uint32_t kBootStartHz = 1000;
constexpr int kBootStartMs = 150;
constexpr uint32_t kBootReadyHz = 2000;
constexpr int kBootReadyMs = 120;
constexpr int kBootReadyGapMs = 100;

constexpr int64_t kStartGuardNs = 4LL * 1000 * 1000 * 1000;
constexpr int64_t kAckBudgetNs = 1200LL * 1000 * 1000;
constexpr int64_t kPostSessionDrainNs = 4LL * 1000 * 1000 * 1000;
constexpr int64_t kMaxSessionNs = 30LL * 60 * 1000 * 1000 * 1000;
constexpr size_t kBatch = 32;
constexpr UBaseType_t kImuPriority = 20;
constexpr UBaseType_t kLoggerPriority = 5;
constexpr size_t kQueueDepth = 1024;
constexpr int64_t kSyncPeriodNs = 2LL * 1000 * 1000 * 1000;
constexpr int64_t kStallTimeoutNs = 10LL * 1000 * 1000 * 1000;
constexpr int64_t kRateWindowNs = 400LL * 1000 * 1000;

ImuDriver* g_driver = nullptr;
int64_t g_sample_period_ns = imu::kNominalPeriodNs;
int64_t g_measured_period_ns = 0;
imu::PeriodDecision g_period_decision;
QueueHandle_t g_queue = nullptr;
std::atomic<uint32_t> g_queue_depth{0};
std::atomic<bool> g_recording{false};
std::atomic<bool> g_imu_done{false};
std::atomic<bool> g_logger_done{false};
std::atomic<uint32_t> g_logger_heartbeat{0};
std::atomic<bool> g_calibration_running{false};
std::atomic<bool> g_session_armed{false};

const char* commandName(const audio_sync::Command& command) {
    static const char* kStartNames[4] = {"?", "S", "U", "O"};
    static const char* kEndNames[4] = {"?", "E", "N", "G"};
    const int index = command.attempt >= 1 && command.attempt <= 3
                          ? command.attempt
                          : 1;
    return (command.kind == audio_sync::Kind::Start ? kStartNames
                                                     : kEndNames)[index];
}

void imuTask(void*) {
    static ImuSample batch[kBatch];
    esp_task_wdt_add(xTaskGetCurrentTaskHandle());
    while (g_recording.load()) {
        esp_task_wdt_reset();
        const size_t count = g_driver->read(batch, kBatch);
        const imu::calib::Bias& bias = imu::calib::current();
        const bool corrected = !imu::calib::isZero(bias);
        for (size_t i = 0; i < count; ++i) {
            if (corrected) {
                imu::calib::apply(bias, batch[i].gyro_dps, batch[i].accel_g);
            }
            if (xQueueSend(g_queue, &batch[i], 0) != pdTRUE) {
                session_logger::noteQueueDropped(1);
            }
        }
        if (count == 0) vTaskDelay(pdMS_TO_TICKS(1));
    }
    esp_task_wdt_delete(xTaskGetCurrentTaskHandle());
    g_imu_done.store(true);
    vTaskDelete(nullptr);
}

void loggerTask(void*) {
    constexpr double kNominalDt = 1.0 / 1600.0;
    static TimestampedVqf vqf(kNominalDt);
    vqf.reset();

    esp_task_wdt_add(xTaskGetCurrentTaskHandle());
    ImuSample sample;
    int64_t last_sync_ns = time_sync::nowMonoNs();

    while (!g_imu_done.load() || uxQueueMessagesWaiting(g_queue) > 0) {
        g_logger_heartbeat.fetch_add(1);
        esp_task_wdt_reset();
        if (xQueueReceive(g_queue, &sample, pdMS_TO_TICKS(20)) == pdTRUE) {
            vqf.update(sample.ts_ns, sample.gyro_dps, sample.accel_g);
            float quat[4];
            vqf.getQuat6D(quat);
            session_logger::writeSamples(&sample, 1);
            session_logger::writeFused(sample.ts_ns, quat, sample.flags);
        }

        const int64_t now_ns = time_sync::nowMonoNs();
        if (now_ns - last_sync_ns > kSyncPeriodNs) {
            session_logger::sync();
            last_sync_ns = now_ns;
        }
    }
    esp_task_wdt_delete(xTaskGetCurrentTaskHandle());
    g_logger_done.store(true);
    vTaskDelete(nullptr);
}

struct Anchor {
    bool present = false;
    audio_sync::Command command{};
    int64_t onset_ns = 0;
};

void waitForStart(session_logger::SyncTimes* sync, Anchor* start_anchor,
                  int64_t* boundary_out) {
    audio_sync::startListen();
    std::printf("[main] listening for the phone start request\n");

    Anchor anchor;
    Anchor end_anchor;
    int64_t boundary = 0;

    for (;;) {
        audio_sync::CommandEvent event;
        if (audio_sync::popCommand(&event)) {
            if (event.cmd.kind == audio_sync::Kind::End) {
                if (anchor.present) {
                    std::printf("[main] %s cancelled the pending start\n",
                                commandName(event.cmd));
                    anchor = Anchor{};
                    boundary = 0;
                    sync->s_onset_ns = 0;
                    sync->s_ack_emit_ns = 0;
                }
                if (!end_anchor.present) {
                    end_anchor.present = true;
                    end_anchor.command = event.cmd;
                    end_anchor.onset_ns = event.detected_ns;
                    sync->e_onset_ns = event.detected_ns;
                }
                int64_t emitted = 0;
                audio_sync::sendCommand(end_anchor.command, &emitted);
                if (sync->e_ack_emit_ns == 0) sync->e_ack_emit_ns = emitted;
                continue;
            }

            if (!anchor.present) {
                anchor.present = true;
                anchor.command = event.cmd;
                anchor.onset_ns = event.detected_ns;
                sync->s_onset_ns = event.detected_ns;
                boundary = time_sync::nextBoundaryNsAfter(
                    anchor.onset_ns + kStartGuardNs);
                std::printf("[main] %s decoded at %lld ns; boundary %lld ns\n",
                            commandName(event.cmd),
                            static_cast<long long>(event.detected_ns),
                            static_cast<long long>(boundary));
            }

            const int64_t now_ns = time_sync::nowUtcNs();
            if (boundary - now_ns > kAckBudgetNs) {
                int64_t emitted = 0;
                audio_sync::sendCommand(anchor.command, &emitted);
                if (sync->s_ack_emit_ns == 0) sync->s_ack_emit_ns = emitted;
            } else {
                std::printf("[main] %s inside the acknowledgement budget; "
                            "not answered\n",
                            commandName(event.cmd));
            }
            continue;
        }

        if (anchor.present && time_sync::nowUtcNs() >= boundary) break;
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    audio_sync::dumpRxStats("pre-session");
    *start_anchor = anchor;
    *boundary_out = boundary;
}

void flushFifo(ImuDriver* driver) {
    static ImuSample scratch[32];
    for (int round = 0; round < 4; ++round) {
        while (driver->read(scratch, 32) > 0) {
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

int64_t measureSamplePeriod(ImuDriver* driver, int64_t window_ns) {
    static ImuSample scratch[32];
    const int64_t hard_deadline = time_sync::nowUtcNs() + 2 * window_ns;

    while (time_sync::nowUtcNs() < hard_deadline) {
        if (driver->read(scratch, 32) == 0) break;
    }

    const int64_t start_ns = time_sync::nowUtcNs();
    const int64_t deadline = start_ns + window_ns;
    int64_t samples = 0;
    while (time_sync::nowUtcNs() < deadline) {
        while (time_sync::nowUtcNs() < deadline) {
            const size_t count = driver->read(scratch, 32);
            if (count == 0) break;
            samples += static_cast<int64_t>(count);
        }
        vTaskDelay(1);
    }
    while (time_sync::nowUtcNs() < hard_deadline) {
        const size_t count = driver->read(scratch, 32);
        if (count == 0) break;
        samples += static_cast<int64_t>(count);
    }
    return imu::SampleGrid::periodFromCounts(
        time_sync::nowUtcNs() - start_ns, samples);
}

int onCalibrate(int argc, char** argv) {
    (void)argc;
    (void)argv;
    if (g_session_armed.load()) {
        std::printf("[calib] refused while a session is armed\n");
        return 1;
    }
    if (g_calibration_running.exchange(true)) {
        std::printf("[calib] already running\n");
        return 1;
    }
    imu::calib::calibrate(*g_driver, "console");
    g_calibration_running.store(false);
    return 0;
}

int onSdTest(int argc, char** argv) {
    if (g_session_armed.load()) {
        std::printf("[sdtest] refused while a session is armed\n");
        return 1;
    }
    uint32_t megabytes = 32;
    uint32_t chunk_kb = 32;
    if (argc >= 2 && sscanf(argv[1], "%u", &megabytes) != 1) return 1;
    if (argc >= 3 && sscanf(argv[2], "%u", &chunk_kb) != 1) return 1;
    if (argc >= 4) {
        int slot = -1;
        if (strcmp(argv[3], "0") == 0) {
            slot = 0;
        } else if (strcmp(argv[3], "1") == 0) {
            slot = 1;
        } else if (strcmp(argv[3], "auto") != 0) {
            return 1;
        }
        if (slot >= 0) {
            const int previous = session_logger::sdInfo().slot;
            if (!session_logger::remountSd(slot)) {
                if (previous >= 0) session_logger::remountSd(previous);
                return 1;
            }
        }
    }
    return session_logger::runSdWriteTest(megabytes, chunk_kb,
                                          g_queue_depth.load())
               ? 0
               : 1;
}

int onSdSession(int argc, char** argv) {
    if (g_session_armed.load()) {
        std::printf("[sdsession] refused while a session is armed\n");
        return 1;
    }
    uint32_t seconds = 30;
    if (argc >= 2 && sscanf(argv[1], "%u", &seconds) != 1) return 1;
    return session_logger::runSdPaceTest(seconds, g_queue_depth.load()) ? 0 : 1;
}

int onSdSet(int argc, char** argv) {
    if (g_session_armed.load()) {
        std::printf("[sdset] refused while a session is armed\n");
        return 1;
    }
    unsigned mhz = 20;
    unsigned width = 4;
    if (argc < 3 || sscanf(argv[1], "%u", &mhz) != 1 ||
        sscanf(argv[2], "%u", &width) != 1) {
        std::printf("[sdset] usage: sdset <MHz 1..40> <width 1|4>\n");
        return 1;
    }
    return session_logger::setSdLink(static_cast<int>(mhz * 1000),
                                     static_cast<int>(width))
               ? 0
               : 1;
}

int onNtp(int argc, char** argv) {
    if (argc > 1) {
        if (strcmp(argv[1], "sync") != 0 || argc > 2) {
            std::printf("[ntp] usage: ntp [sync]\n");
            return 1;
        }
        if (g_session_armed.load() || sntp_sync::stepLocked()) {
            std::printf("[ntp] clock is locked; no step allowed\n");
            sntp_sync::printStatus();
            return 1;
        }
        sntp_sync::syncOnce(true);
    }
    sntp_sync::printStatus();
    return 0;
}

void startConsole() {
    esp_console_repl_config_t repl_config = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    repl_config.prompt = "p4> ";
    esp_console_repl_t* repl = nullptr;
    if (esp_console_new_repl_stdio(&repl_config, &repl) != ESP_OK) {
        std::printf("[main] console unavailable\n");
        return;
    }

    esp_console_cmd_t command = {};
    command.command = "calibrate";
    command.help = "run the zero-rate offset calibration";
    command.func = &onCalibrate;
    esp_console_cmd_register(&command);

    command = {};
    command.command = "sdtest";
    command.help = "sdtest [MB=32] [chunkKB=32] [slot 0|1|auto]";
    command.func = &onSdTest;
    esp_console_cmd_register(&command);

    command = {};
    command.command = "sdsession";
    command.help = "sdsession [seconds=30]";
    command.func = &onSdSession;
    esp_console_cmd_register(&command);

    command = {};
    command.command = "sdset";
    command.help = "sdset <MHz 1..40> <width 1|4>";
    command.func = &onSdSet;
    esp_console_cmd_register(&command);

    command = {};
    command.command = "ntp";
    command.help = "ntp [sync]";
    command.func = &onNtp;
    esp_console_cmd_register(&command);

    esp_console_register_help_command();
    esp_console_start_repl(repl);
}

}  // namespace

extern "C" void app_main() {
    esp_err_t nvs = nvs_flash_init();
    if (nvs == ESP_ERR_NVS_NO_FREE_PAGES ||
        nvs == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs = nvs_flash_init();
    }
    if (nvs != ESP_OK) {
        std::printf("[main] NVS init failed (%s)\n", esp_err_to_name(nvs));
    }

    const bool audio_ok = audio_sync::init();
    if (audio_ok) {
        audio_sync::beep(kBootStartHz, kBootStartMs);
    } else {
        std::printf("[main] audio init failed; continuing for diagnostics\n");
    }

    spi_device_handle_t imu_device = nullptr;
    if (!imu_bus::init(&imu_device)) {
        std::printf("[main] SPI init failed\n");
        return;
    }
    imu_clock::release();
    auto detected = imu_detect::detect(imu_device);
    if (!detected.driver) {
        std::printf("[main] no IMU detected; diagnostics only\n");
    } else {
        std::printf("[main] detected %s (WHO_AM_I=0x%02x)\n",
                    detected.driver->name(), detected.who_am_i);
    }

    if (!session_logger::initSd()) {
        std::printf("[main] SD mount failed\n");
        return;
    }
    if (!detected.driver) {
        std::printf("[main] bring-up complete without an IMU; halting\n");
        return;
    }

    if (!detected.driver->start(1600)) {
        std::printf("[main] IMU start failed\n");
        return;
    }
    g_driver = detected.driver.get();
    std::printf("[main] IMU streaming at %lu Hz\n",
                static_cast<unsigned long>(g_driver->actualOdrHz()));

    QueueHandle_t queue = nullptr;
    size_t queue_depth = 0;
    for (size_t depth : {kQueueDepth, size_t{512}, size_t{256}}) {
        queue = xQueueCreate(depth, sizeof(ImuSample));
        if (queue) {
            queue_depth = depth;
            break;
        }
    }
    g_queue = queue;
    if (!g_queue) {
        std::printf("[main] sample queue allocation failed\n");
        return;
    }
    g_queue_depth.store(static_cast<uint32_t>(queue_depth));

    g_calibration_running.store(true);
    imu::calib::calibrate(*g_driver, "boot");
    g_calibration_running.store(false);

    const bool crystal_locked =
        g_driver->clockSource() == ImuClockSource::External32k;
    const int64_t warm_period_ns = measureSamplePeriod(g_driver, kRateWindowNs);
    const int64_t confirm_period_ns =
        measureSamplePeriod(g_driver, kRateWindowNs);
    g_measured_period_ns =
        confirm_period_ns > 0 ? confirm_period_ns : warm_period_ns;
    g_period_decision = imu::choosePeriodConfirmed(
        crystal_locked, warm_period_ns, confirm_period_ns);
    g_sample_period_ns = g_period_decision.period_ns;
    g_driver->setSamplePeriodNs(g_sample_period_ns);
    std::printf("[main] sample period %lld ns (%s)\n",
                static_cast<long long>(g_sample_period_ns),
                imu::rateSourceText(g_period_decision.source,
                                    g_period_decision.suspect));

#if CONFIG_RECORDER_WIFI_ENABLED
    if (session_logger::sdInfo().slot == 1) {
        sntp_sync::setUnavailable(
            "sd-slot-conflict",
            "the card occupies the slot needed by the C6 SDIO link");
    } else {
        sntp_sync::syncOnce();
    }
#else
    sntp_sync::setUnavailable("disabled", "built without Wi-Fi/SNTP");
#endif

    startConsole();

    if (!audio_ok) {
        std::printf("[main] audio is required for the command link\n");
        return;
    }
    audio_sync::beep(kBootReadyHz, kBootReadyMs);
    vTaskDelay(pdMS_TO_TICKS(kBootReadyGapMs));
    audio_sync::beep(kBootReadyHz, kBootReadyMs);
    std::printf("[main] ready; waiting for the phone\n");

    sntp_sync::setStepLocked(true);
    session_logger::SyncTimes sync;
    Anchor start_anchor;
    int64_t boundary = 0;
    waitForStart(&sync, &start_anchor, &boundary);

    g_session_armed.store(true);
    while (g_calibration_running.load()) vTaskDelay(pdMS_TO_TICKS(20));

    while (time_sync::nowUtcNs() < boundary) vTaskDelay(pdMS_TO_TICKS(5));
    flushFifo(g_driver);

    char date[12];
    time_sync::sessionDateStamp(date, sizeof(date));
    session_logger::SessionConfig config;
    config.date = date;
    config.run_id = session_logger::nextRunId();
    config.imu_name = g_driver->name();
    config.clock_source =
        g_driver->clockSource() == ImuClockSource::External32k
            ? "clkkin-32k"
            : "internal-rc";
    config.fw_version = kFirmwareVersion;
    config.odr_hz = g_driver->actualOdrHz();
    config.boundary_ns = boundary;
    config.sample_period_ns = g_sample_period_ns;
    config.measured_period_ns = g_measured_period_ns;
    config.rate_source = imu::rateSourceText(g_period_decision.source,
                                             g_period_decision.suspect);
    config.calib_status = imu::calib::status();
    const imu::calib::Bias& bias = imu::calib::current();
    for (int axis = 0; axis < 3; ++axis) {
        config.calib_accel_bias_g[axis] = bias.accel_g[axis];
        config.calib_gyro_bias_dps[axis] = bias.gyro_dps[axis];
    }

    if (!session_logger::beginSession(config)) {
        std::printf("[main] cannot open session files\n");
        return;
    }
    std::printf("[main] recording %s_%s_%s\n", config.date.c_str(),
                config.run_id.c_str(), config.imu_name.c_str());

    g_driver->resetTimebase();
    g_driver->takeOverflowCount();
    g_driver->takeClampCount();

    g_recording.store(true);
    if (xTaskCreate(imuTask, "imu", 4096, nullptr, kImuPriority, nullptr) !=
        pdPASS) {
        g_imu_done.store(true);
    }
    if (xTaskCreate(loggerTask, "logger", 8192, nullptr, kLoggerPriority,
                    nullptr) != pdPASS) {
        g_logger_done.store(true);
    }

    const int64_t session_start_ns = time_sync::nowMonoNs();
    int64_t last_progress_ns = session_start_ns;
    uint32_t last_heartbeat = 0;
    bool stopped_early = false;
    Anchor end_anchor;

    while (time_sync::nowMonoNs() - session_start_ns < kMaxSessionNs) {
        audio_sync::CommandEvent event;
        if (audio_sync::popCommand(&event)) {
            if (event.cmd.kind == audio_sync::Kind::End) {
                if (!end_anchor.present) {
                    end_anchor.present = true;
                    end_anchor.command = event.cmd;
                    end_anchor.onset_ns = event.detected_ns;
                    sync.e_onset_ns = event.detected_ns;
                }
                audio_sync::sendCommand(end_anchor.command,
                                        &sync.e_ack_emit_ns);
                break;
            }
            if (event.cmd.kind == audio_sync::Kind::Start) {
                if (!start_anchor.present) {
                    start_anchor.present = true;
                    start_anchor.command = event.cmd;
                    start_anchor.onset_ns = event.detected_ns;
                }
                audio_sync::sendCommand(start_anchor.command, nullptr);
            }
        }

        const uint32_t heartbeat = g_logger_heartbeat.load();
        if (heartbeat != last_heartbeat) {
            last_heartbeat = heartbeat;
            last_progress_ns = time_sync::nowMonoNs();
        } else if (time_sync::nowMonoNs() - last_progress_ns >
                   kStallTimeoutNs) {
            std::printf("[main] logger stalled; finalizing\n");
            stopped_early = true;
            break;
        }
        if (session_logger::writeFailed()) {
            std::printf("[main] SD write failure; finalizing\n");
            for (int i = 0; i < 3; ++i) {
                audio_sync::beep(kBootStartHz, 120);
                vTaskDelay(pdMS_TO_TICKS(120));
            }
            stopped_early = true;
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    g_recording.store(false);
    for (int i = 0; i < 100 && !g_imu_done.load(); ++i) {
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    for (int i = 0; i < 100 && !g_logger_done.load(); ++i) {
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    session_logger::noteFifoDropped(g_driver->takeOverflowCount());
    session_logger::noteGridClamped(g_driver->takeClampCount());
    session_logger::endSession(boundary, sync, audio_sync::rxStats());
    std::printf("[main] session complete%s\n",
                stopped_early ? " (ended early)" : "");

    const int64_t drain_end = time_sync::nowUtcNs() + kPostSessionDrainNs;
    while (time_sync::nowUtcNs() < drain_end) {
        audio_sync::CommandEvent event;
        if (audio_sync::popCommand(&event)) {
            if (event.cmd.kind == audio_sync::Kind::End) {
                if (!end_anchor.present) {
                    end_anchor.present = true;
                    end_anchor.command = event.cmd;
                    end_anchor.onset_ns = event.detected_ns;
                }
                audio_sync::sendCommand(end_anchor.command, nullptr);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    audio_sync::dumpRxStats("post-session");

    std::printf("[main] resetting for the next session\n");
    std::fflush(stdout);
    vTaskDelay(pdMS_TO_TICKS(200));
    esp_restart();
}

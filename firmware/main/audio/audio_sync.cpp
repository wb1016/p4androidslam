#include "audio_sync.h"

#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "app_pins.h"
#include "driver/i2c_master.h"
#include "driver/i2s_std.h"
#include "esp_codec_dev.h"
#include "esp_codec_dev_defaults.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "sync/time_sync.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace audio_sync {
namespace {

constexpr int kSampleRate = morse::kFs;
constexpr int kBlockSamples = morse::kBlockSamples;
constexpr float kToneAmplitude = 30000.0f;
constexpr int kTxDrainChunks = 4;
constexpr UBaseType_t kTxPriority = 10;
constexpr int64_t kNsPerSample = 1'000'000'000LL / kSampleRate;
constexpr int64_t kRxLatencyNs = 5LL * 1000 * 1000;
constexpr int64_t kTxLatencyNs = 2LL * 1000 * 1000;

i2s_chan_handle_t s_tx = nullptr;
i2s_chan_handle_t s_rx = nullptr;
QueueHandle_t s_commands = nullptr;
std::atomic<bool> s_listening{false};
morse::Decoder s_decoder;

struct QueueItem {
    Command command;
    int64_t detected_ns;
    uint8_t confirmed;
};

void publish(const morse::Event& event) {
    if (event.onset_ns < s_decoder.muteUntilNs()) return;
    const QueueItem item{event.cmd, event.onset_ns, 1};
    xQueueSend(s_commands, &item, 0);
}

void listenTask(void*) {
    static int16_t accumulator[kBlockSamples];
    static int16_t chunk[512];
    int accumulated = 0;

    while (s_listening.load(std::memory_order_relaxed)) {
        size_t bytes = 0;
        if (i2s_channel_read(s_rx, chunk, sizeof(chunk), &bytes,
                             pdMS_TO_TICKS(50)) != ESP_OK ||
            bytes == 0) {
            continue;
        }
        const size_t samples = bytes / sizeof(int16_t);
        const int64_t first_sample_ns =
            time_sync::nowUtcNs() - kRxLatencyNs -
            static_cast<int64_t>(samples) * kNsPerSample;
        for (size_t i = 0; i < samples; ++i) {
            const int64_t sample_ns = first_sample_ns + i * kNsPerSample;
            accumulator[accumulated++] = chunk[i];
            if (accumulated == kBlockSamples) {
                const int64_t block_ns =
                    sample_ns - (kBlockSamples - 1) * kNsPerSample;
                s_decoder.stepBlock(accumulator, block_ns);
                morse::Event event;
                while (s_decoder.poll(&event)) publish(event);
                accumulated = 0;
            }
        }
    }
    vTaskDelete(nullptr);
}

void toneMs(float frequency_hz, int duration_ms, int64_t* emit_ns_out) {
    static int16_t buffer[kBlockSamples];
    const int chunks = (duration_ms * kSampleRate / 1000) / kBlockSamples;
    const float step =
        2.0f * static_cast<float>(M_PI) * frequency_hz / kSampleRate;
    float phase = 0.0f;
    for (int chunk = 0; chunk < chunks; ++chunk) {
        for (int i = 0; i < kBlockSamples; ++i) {
            buffer[i] = static_cast<int16_t>(kToneAmplitude * std::sin(phase));
            phase += step;
        }
        if (emit_ns_out && *emit_ns_out == 0) {
            *emit_ns_out = time_sync::nowUtcNs() + kTxLatencyNs;
        }
        size_t written = 0;
        i2s_channel_write(s_tx, buffer, sizeof(buffer), &written,
                          portMAX_DELAY);
    }
}

void silenceMs(int duration_ms) {
    static int16_t zeros[kBlockSamples] = {};
    const int chunks = (duration_ms * kSampleRate / 1000) / kBlockSamples;
    for (int chunk = 0; chunk < chunks; ++chunk) {
        size_t written = 0;
        i2s_channel_write(s_tx, zeros, sizeof(zeros), &written,
                          portMAX_DELAY);
    }
}

int64_t waitForTurnaround() {
    const int64_t start_ns = time_sync::nowUtcNs();
    while (time_sync::nowUtcNs() - start_ns < morse::kTurnaroundMaxWaitNs) {
        if (morse::turnaroundWaitNs(s_decoder.lastToneNs(),
                                    time_sync::nowUtcNs()) == 0) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    const int64_t waited_ms = (time_sync::nowUtcNs() - start_ns) / 1'000'000LL;
    if (waited_ms > 0) {
        std::printf("[morse] waited %lld ms for channel quiet%s\n",
                    static_cast<long long>(waited_ms),
                    waited_ms * 1'000'000LL >= morse::kTurnaroundMaxWaitNs
                        ? " (capped)"
                        : "");
    }
    return waited_ms;
}

esp_codec_dev_handle_t openCodec(i2c_master_bus_handle_t i2c) {
    audio_codec_i2c_cfg_t i2c_config = {};
    i2c_config.port = 0;
    i2c_config.addr = ES8311_CODEC_DEFAULT_ADDR;
    i2c_config.bus_handle = i2c;
    const audio_codec_ctrl_if_t* control = audio_codec_new_i2c_ctrl(&i2c_config);
    if (!control) return nullptr;

    audio_codec_i2s_cfg_t i2s_config = {};
    i2s_config.port = I2S_NUM_0;
    i2s_config.rx_handle = s_rx;
    i2s_config.tx_handle = s_tx;
    const audio_codec_data_if_t* data = audio_codec_new_i2s_data(&i2s_config);
    if (!data) return nullptr;

    const audio_codec_gpio_if_t* gpio = audio_codec_new_gpio();
    if (!gpio) return nullptr;

    es8311_codec_cfg_t codec_config = {};
    codec_config.ctrl_if = control;
    codec_config.gpio_if = gpio;
    codec_config.codec_mode = ESP_CODEC_DEV_WORK_MODE_BOTH;
    codec_config.master_mode = false;
    codec_config.use_mclk = true;
    codec_config.pa_pin = app_pins::kPaEnable;
    codec_config.pa_reverted = false;
    codec_config.hw_gain.pa_voltage = 5.0;
    codec_config.hw_gain.codec_dac_voltage = 3.3;
    codec_config.mclk_div = 256;
    const audio_codec_if_t* codec = es8311_codec_new(&codec_config);
    if (!codec) return nullptr;

    esp_codec_dev_cfg_t device_config = {};
    device_config.dev_type = ESP_CODEC_DEV_TYPE_IN_OUT;
    device_config.codec_if = codec;
    device_config.data_if = data;
    esp_codec_dev_handle_t device = esp_codec_dev_new(&device_config);
    if (!device) return nullptr;

    esp_codec_dev_sample_info_t sample = {};
    sample.bits_per_sample = 16;
    sample.channel = 1;
    sample.sample_rate = kSampleRate;
    if (esp_codec_dev_open(device, &sample) != ESP_CODEC_DEV_OK) {
        return nullptr;
    }
    if (esp_codec_dev_set_out_vol(device, 100) != ESP_CODEC_DEV_OK) {
        return nullptr;
    }
    if (esp_codec_dev_set_in_gain(device, 42.0) != ESP_CODEC_DEV_OK) {
        return nullptr;
    }
    return device;
}

}  // namespace

bool init() {
    s_commands = xQueueCreate(4, sizeof(QueueItem));
    if (!s_commands) return false;
    s_decoder.resetSession();

    i2s_chan_config_t channel_config = {};
    channel_config.id = I2S_NUM_0;
    channel_config.role = I2S_ROLE_MASTER;
    channel_config.dma_desc_num = 6;
    channel_config.dma_frame_num = 240;
    channel_config.auto_clear = true;
    if (i2s_new_channel(&channel_config, &s_tx, &s_rx) != ESP_OK) return false;

    i2s_std_config_t std_config = {};
    std_config.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(kSampleRate);
    std_config.clk_cfg.mclk_multiple = I2S_MCLK_MULTIPLE_256;
    std_config.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
        I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO);
    std_config.gpio_cfg.mclk = static_cast<gpio_num_t>(app_pins::kI2sMclk);
    std_config.gpio_cfg.bclk = static_cast<gpio_num_t>(app_pins::kI2sSclk);
    std_config.gpio_cfg.ws = static_cast<gpio_num_t>(app_pins::kI2sLrck);
    std_config.gpio_cfg.dout = static_cast<gpio_num_t>(app_pins::kI2sDout);
    std_config.gpio_cfg.din = static_cast<gpio_num_t>(app_pins::kI2sDin);
    if (i2s_channel_init_std_mode(s_tx, &std_config) != ESP_OK) return false;
    if (i2s_channel_init_std_mode(s_rx, &std_config) != ESP_OK) return false;
    if (i2s_channel_enable(s_tx) != ESP_OK) return false;
    if (i2s_channel_enable(s_rx) != ESP_OK) return false;

    i2c_master_bus_handle_t i2c = nullptr;
    i2c_master_bus_config_t i2c_config = {};
    i2c_config.i2c_port = 0;
    i2c_config.sda_io_num = static_cast<gpio_num_t>(app_pins::kI2cSda);
    i2c_config.scl_io_num = static_cast<gpio_num_t>(app_pins::kI2cScl);
    i2c_config.clk_source = I2C_CLK_SRC_DEFAULT;
    i2c_config.glitch_ignore_cnt = 7;
    i2c_config.flags.enable_internal_pullup = true;
    if (i2c_new_master_bus(&i2c_config, &i2c) != ESP_OK) return false;

    const int address = ES8311_CODEC_DEFAULT_ADDR >> 1;
    if (i2c_master_probe(i2c, address, 50) == ESP_OK) {
        std::printf("[i2c] ES8311 acknowledged at 0x%02X (SDA=%d SCL=%d)\n",
                    address, app_pins::kI2cSda, app_pins::kI2cScl);
    } else {
        std::printf("[i2c] no ES8311 response at 0x%02X (SDA=%d SCL=%d)\n",
                    address, app_pins::kI2cSda, app_pins::kI2cScl);
    }

    return openCodec(i2c) != nullptr;
}

void startListen() {
    s_listening.store(true, std::memory_order_relaxed);
    if (xTaskCreate(listenTask, "morse_rx", 8192, nullptr, 5, nullptr) !=
        pdPASS) {
        s_listening.store(false, std::memory_order_relaxed);
        std::printf("[morse] receive task creation failed\n");
    }
}

bool popCommand(CommandEvent* out) {
    if (!out || !s_commands) return false;
    QueueItem item;
    if (xQueueReceive(s_commands, &item, 0) != pdTRUE) return false;
    out->cmd = item.command;
    out->detected_ns = item.detected_ns;
    out->confirmed = item.confirmed != 0;
    return true;
}

bool sendCommand(Command command, int64_t* emit_ns_out) {
    const int total_ms = morse::messageMs(command);
    const UBaseType_t saved_priority = uxTaskPriorityGet(nullptr);
    vTaskPrioritySet(nullptr, kTxPriority);

    waitForTurnaround();
    s_decoder.muteUntil(time_sync::nowUtcNs() +
                        static_cast<int64_t>(total_ms) * 1'000'000LL +
                        morse::kReverbMuteNs);

    morse::Sym symbols[morse::kMaxElements];
    const int count = morse::encodeLetter(command, symbols);
    constexpr int kElementMs = static_cast<int>(morse::kElementNs / 1'000'000LL);
    constexpr int kElementGapMs =
        static_cast<int>(morse::kElementGapNs / 1'000'000LL);
    constexpr int kRepeatGapMs =
        static_cast<int>(morse::kRepeatGapNs / 1'000'000LL);

    int64_t emit_ns = 0;
    for (int repeat = 0; repeat < 2; ++repeat) {
        for (int index = 0; index < count; ++index) {
            const float frequency =
                symbols[index] == morse::Sym::Dot ? 6000.0f : 3000.0f;
            toneMs(frequency, kElementMs,
                   (repeat == 0 && index == 0) ? &emit_ns : nullptr);
            if (index + 1 < count) silenceMs(kElementGapMs);
        }
        if (repeat == 0) silenceMs(kRepeatGapMs);
    }
    silenceMs(20 * kTxDrainChunks);
    s_decoder.muteUntil(time_sync::nowUtcNs() + morse::kReverbMuteNs);
    s_decoder.armResetAfterMute();

    if (emit_ns_out) *emit_ns_out = emit_ns;
    vTaskPrioritySet(nullptr, saved_priority);
    return emit_ns != 0;
}

void beep(uint32_t frequency_hz, int duration_ms) {
    const UBaseType_t saved_priority = uxTaskPriorityGet(nullptr);
    vTaskPrioritySet(nullptr, kTxPriority);
    toneMs(static_cast<float>(frequency_hz), duration_ms, nullptr);
    silenceMs(20 * kTxDrainChunks);
    vTaskPrioritySet(nullptr, saved_priority);
}

morse::Stats rxStats() { return s_decoder.stats(); }

void dumpRxStats(const char* tag) {
    const morse::Stats stats = s_decoder.stats();
    std::printf(
        "[morse] %s rx: blocks=%lu muted=%lu elements=%lu letters=%lu "
        "messages=%lu edges=%lu peak=%.0f | abort votes=%lu noise=%lu "
        "symbols=%lu letter=%lu unconfirmed=%lu mismatch=%lu\n",
        tag ? tag : "-", static_cast<unsigned long>(stats.blocks),
        static_cast<unsigned long>(stats.blocks_muted),
        static_cast<unsigned long>(stats.elements),
        static_cast<unsigned long>(stats.letters),
        static_cast<unsigned long>(stats.messages),
        static_cast<unsigned long>(stats.edges),
        static_cast<double>(stats.peak_amp),
        static_cast<unsigned long>(stats.abort_votes),
        static_cast<unsigned long>(stats.abort_noise),
        static_cast<unsigned long>(stats.abort_symbols),
        static_cast<unsigned long>(stats.abort_letter),
        static_cast<unsigned long>(stats.abort_unconfirmed),
        static_cast<unsigned long>(stats.abort_mismatch));
}

}  // namespace audio_sync

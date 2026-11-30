#include "imu_clock.h"

#include <cmath>
#include <cstdio>

#include "app_pins.h"
#include "driver/gpio.h"
#include "driver/ledc.h"

namespace imu_clock {
namespace {

constexpr ledc_mode_t kMode = LEDC_LOW_SPEED_MODE;
constexpr ledc_timer_t kTimer = LEDC_TIMER_1;
constexpr ledc_channel_t kChannel = LEDC_CHANNEL_1;
constexpr ledc_clk_cfg_t kClock = LEDC_USE_PLL_DIV_CLK;

bool s_configured = false;

bool configure(uint32_t frequency_hz, ledc_timer_bit_t resolution,
               uint32_t duty) {
    ledc_timer_config_t timer = {};
    timer.speed_mode = kMode;
    timer.timer_num = kTimer;
    timer.duty_resolution = resolution;
    timer.freq_hz = frequency_hz;
    timer.clk_cfg = kClock;
    if (ledc_timer_config(&timer) != ESP_OK) return false;

    ledc_channel_config_t channel = {};
    channel.gpio_num = app_pins::kImuClockOut;
    channel.speed_mode = kMode;
    channel.channel = kChannel;
    channel.timer_sel = kTimer;
    channel.duty = duty;
    if (ledc_channel_config(&channel) != ESP_OK) return false;
    s_configured = true;

    const uint32_t achieved = ledc_get_freq(kMode, kTimer);
    std::printf("[imu_clock] LEDC %lu Hz on GPIO%d (requested %lu Hz)\n",
                static_cast<unsigned long>(achieved), app_pins::kImuClockOut,
                static_cast<unsigned long>(frequency_hz));
    return std::abs(static_cast<int64_t>(achieved) -
                    static_cast<int64_t>(frequency_hz)) <= 1;
}

}  // namespace

bool startExternal32k() {
    // 80 MHz / 32 kHz = 2500 = (2 + 113/256) * 2^10.
    return configure(32000, LEDC_TIMER_10_BIT, 512);
}

bool startDataEnable1600() {
    // 80 MHz / 1.6 kHz = 50000 = (195 + 80/256) * 2^8.
    return configure(1600, LEDC_TIMER_8_BIT, 128);
}

void release() {
    if (s_configured) {
        ledc_stop(kMode, kChannel, 0);
        s_configured = false;
    }
    gpio_config_t io = {};
    io.pin_bit_mask = 1ULL << app_pins::kImuClockOut;
    io.mode = GPIO_MODE_INPUT;
    io.pull_up_en = GPIO_PULLUP_DISABLE;
    io.pull_down_en = GPIO_PULLDOWN_DISABLE;
    gpio_config(&io);
}

}  // namespace imu_clock

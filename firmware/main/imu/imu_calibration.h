#pragma once

#include <cstdint>

#ifdef ESP_PLATFORM
class ImuDriver;
#endif

namespace imu {
namespace calib {

struct Bias {
    float accel_g[3] = {0.f, 0.f, 0.f};
    float gyro_dps[3] = {0.f, 0.f, 0.f};
};

enum class Status : uint8_t {
    Ok = 0,
    SettleMotion,
    AcquireMotion,
    NoGravityAxis,
    SampleTimeout,
    Implausible,
};

const char* statusName(Status status);

constexpr int kSettleChecks = 6;
constexpr int64_t kSettleCheckMs = 500;
constexpr int64_t kPreAcquireDelayMs = 500;
constexpr int64_t kAcquireMs = 3000;
constexpr int64_t kSampleWaitMs = 1000;
constexpr float kStillEpsG = 0.1f;
constexpr float kGravityEpsG = 0.1f;
constexpr float kMaxAccelBiasG = 0.5f;
constexpr float kMaxGyroBiasDps = 50.0f;

struct SampleSource {
    virtual ~SampleSource() = default;
    virtual bool waitAccel(float out_g[3]) = 0;
    virtual bool waitGyro(float out_dps[3]) = 0;
    virtual void sleepMs(uint32_t ms) = 0;
    virtual int64_t nowMs() const = 0;
};

Status run(SampleSource& source, Bias* out);
bool plausible(const Bias& bias);
bool isZero(const Bias& bias);
void apply(const Bias& bias, float gyro_dps[3], float accel_g[3]);

struct Outcome {
    const Bias* bias = nullptr;
    Status status = Status::SampleTimeout;
    bool used_stored = false;
};

Outcome resolve(Status fresh_status, const Bias& fresh, bool have_stored,
                const Bias& stored);

#ifdef ESP_PLATFORM
bool loadNvs(const char* chip, Bias* out);
bool saveNvs(const char* chip, const Bias& bias);
const char* calibrate(ImuDriver& driver, const char* trigger);
const Bias& current();
const char* status();
#endif

}  // namespace calib
}  // namespace imu

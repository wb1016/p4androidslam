#pragma once

#include <cstddef>
#include <cstdint>

#include "imu/sample_grid.h"

// Bit 0 marks the first sample after a FIFO-overflow re-anchor.
constexpr uint8_t kSampleFlagResync = 1u << 0;

struct ImuSample {
    int64_t ts_ns = 0;
    float gyro_dps[3] = {};
    float accel_g[3] = {};
    float temp_c = 0.0f;
    uint32_t flags = 0;
};

enum class ImuClockSource {
    InternalRC,
    External32k,
};

class ImuDriver {
public:
    virtual ~ImuDriver() = default;

    virtual const char* name() const = 0;
    virtual ImuClockSource clockSource() const = 0;
    virtual bool start(uint32_t requested_odr_hz) = 0;
    virtual uint32_t actualOdrHz() const = 0;
    virtual size_t read(ImuSample* out, size_t capacity) = 0;

    // Start a new timestamp grid at the current clock. Also clears a pending
    // resync flag so the first record of a session is not marked as overflow.
    virtual void resetTimebase() = 0;
    virtual void setSamplePeriodNs(int64_t period_ns) = 0;
    virtual int64_t samplePeriodNs() const = 0;
    virtual uint32_t takeClampCount() = 0;
    virtual uint32_t takeOverflowCount() = 0;
};

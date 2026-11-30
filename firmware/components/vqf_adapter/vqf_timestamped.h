#pragma once

#include <cmath>
#include <cstdint>
#include <memory>

#include "vqf.hpp"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// Adapter that gives the upstream VQF filter a timestamped update interface.
// The filter itself is unchanged upstream code; this wrapper converts units,
// derives dt from the sample timestamps, and scales the gyro increment so a
// re-anchored or slightly irregular grid still integrates the measured time.

class TimestampedVqf {
public:
    explicit TimestampedVqf(double nominal_dt_s)
        : nominal_dt_s_(nominal_dt_s),
          filter_(std::make_unique<VQF>(static_cast<vqf_real_t>(nominal_dt_s))) {}

    void reset() {
        filter_ = std::make_unique<VQF>(
            static_cast<vqf_real_t>(nominal_dt_s_));
        last_ts_ns_ = 0;
        have_last_ = false;
    }

    void update(int64_t ts_ns, const float gyro_dps[3],
                const float accel_g[3]) {
        double dt = nominal_dt_s_;
        if (have_last_ && ts_ns > last_ts_ns_) {
            dt = static_cast<double>(ts_ns - last_ts_ns_) * 1e-9;
            if (dt < 0.5 * nominal_dt_s_) dt = 0.5 * nominal_dt_s_;
            if (dt > 2.0 * nominal_dt_s_) dt = 2.0 * nominal_dt_s_;
        }
        last_ts_ns_ = ts_ns;
        have_last_ = true;

        const double scale = dt / nominal_dt_s_;
        const vqf_real_t gyro[3] = {
            static_cast<vqf_real_t>(gyro_dps[0] * (M_PI / 180.0) * scale),
            static_cast<vqf_real_t>(gyro_dps[1] * (M_PI / 180.0) * scale),
            static_cast<vqf_real_t>(gyro_dps[2] * (M_PI / 180.0) * scale),
        };
        const vqf_real_t accel[3] = {
            static_cast<vqf_real_t>(accel_g[0] * 9.80665),
            static_cast<vqf_real_t>(accel_g[1] * 9.80665),
            static_cast<vqf_real_t>(accel_g[2] * 9.80665),
        };
        filter_->updateGyr(gyro);
        filter_->updateAcc(accel);
    }

    void getQuat6D(float out[4]) const {
        vqf_real_t quat[4];
        filter_->getQuat6D(quat);
        for (int i = 0; i < 4; ++i) out[i] = static_cast<float>(quat[i]);
    }

private:
    double nominal_dt_s_;
    std::unique_ptr<VQF> filter_;
    int64_t last_ts_ns_ = 0;
    bool have_last_ = false;
};

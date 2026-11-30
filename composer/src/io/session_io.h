#pragma once

#include <cstdint>
#include <string>
#include <vector>

// Session file contracts used by the composer front-end.
//
// Input:  phone/imu_raw.csv or composer/vio_imu.csv
//         ts_ntp_ns,ts_mono_ns,ts_gps_ns,gx_dps,gy_dps,gz_dps,ax_g,ay_g,az_g
//         Gyro-only and accel-only rows are valid; empty cells mean the row
//         does not carry that sensor.
// Output: composer/gt_orientation.csv
//         ts_ns,qw,qx,qy,qz,px,py,pz
namespace session_io {

struct ImuSample {
    int64_t ts_ntp_ns = 0;
    int64_t ts_mono_ns = 0;
    int64_t ts_gps_ns = 0;
    double gyro_dps[3] = {0.0, 0.0, 0.0};
    double accel_g[3] = {0.0, 0.0, 0.0};
    bool has_gyro = false;
    bool has_accel = false;
};

struct PoseSample {
    int64_t ts_ns = 0;
    double q[4] = {1.0, 0.0, 0.0, 0.0};  // w, x, y, z
    double p[3] = {0.0, 0.0, 0.0};
};

// Reads a nine-column IMU CSV. A malformed row is an error, not a zero-filled
// sample: a zero timestamp or a zero gyro silently changes the estimator.
bool read_imu_csv(const std::string& path, std::vector<ImuSample>* samples,
                  std::string* error);

// Writes the GT orientation CSV, creating parent directories.
bool write_gt_csv(const std::string& path, const std::vector<PoseSample>& poses,
                  std::string* error);

}  // namespace session_io

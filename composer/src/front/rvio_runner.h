#pragma once

#include <cstdint>
#include <string>

namespace front {

struct RvioOptions {
    std::string settings_file;
    std::string video_path;
    std::string imu_csv;
    std::string meta_json_path;
    std::string out_csv;
    int64_t video_t0_ns = 0;
};

// Decodes the session video through ffmpeg, feeds the synchronized IMU stream
// to the estimator, and writes the GT CSV. Returns 0 only when at least one
// pose was produced.
int run_rvio(const RvioOptions& options);

}  // namespace front

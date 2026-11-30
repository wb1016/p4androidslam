#pragma once

#include <cstdint>

namespace front {

struct RvioOptions;

// Absolute UTC stamp of the first decoded frame.
//
// Resolution order:
//   1. an explicit --video-t0-ns value;
//   2. video_start_utc_ns from the phone metadata;
//   3. start_boundary_utc_ns from the same file;
//   4. the first IMU timestamp.
//
// The metadata path is explicit because the VIO input normally lives in
// composer/, while the phone metadata lives in phone/.
int64_t resolve_video_t0_ns(const RvioOptions& options, int64_t first_imu_ns);

}  // namespace front

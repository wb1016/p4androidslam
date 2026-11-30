#pragma once

#include <cstddef>
#include <cstdint>

// Pure planning and statistics for the console SD write test. Kept free of
// ESP-IDF so the arithmetic and percentile rules can be tested on a host.

namespace sd_test {

struct Plan {
    uint32_t megabytes = 0;
    uint32_t chunk_bytes = 0;
    uint32_t chunk_count = 0;
};

constexpr uint64_t kBytesPerSample = 44 + 32;
constexpr uint32_t kOdrHz = 1600;
constexpr int64_t kSamplePeriodNs = 1'000'000'000LL / kOdrHz;
constexpr uint64_t kSessionBytesPerSecond = kBytesPerSample * kOdrHz;

inline const char* makePlan(uint32_t megabytes, uint32_t chunk_kb, Plan* out) {
    if (!out) return "null plan";
    if (megabytes == 0 || megabytes > 512) return "megabytes must be 1..512";
    if (chunk_kb < 4 || chunk_kb > 1024) return "chunk_kb must be 4..1024";
    if (chunk_kb % 4 != 0) return "chunk_kb must be a multiple of 4";
    const uint64_t chunk_bytes = static_cast<uint64_t>(chunk_kb) * 1024;
    const uint64_t count =
        (static_cast<uint64_t>(megabytes) * 1024 * 1024) / chunk_bytes;
    if (count == 0) return "chunk is larger than the requested write";
    if (count > 65536) return "too many chunks";
    out->megabytes = megabytes;
    out->chunk_bytes = static_cast<uint32_t>(chunk_bytes);
    out->chunk_count = static_cast<uint32_t>(count);
    return nullptr;
}

// Nearest-rank percentile over an ascending array.
inline uint32_t percentileUs(const uint32_t* sorted, size_t count,
                             uint32_t percentile) {
    if (!sorted || count == 0) return 0;
    if (percentile == 0) return sorted[0];
    if (percentile >= 100) return sorted[count - 1];
    const size_t rank = (static_cast<size_t>(percentile) * count + 99) / 100;
    return sorted[rank == 0 ? 0 : rank - 1];
}

}  // namespace sd_test

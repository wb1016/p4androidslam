#pragma once

#include <cstdint>

// Every timestamp crossing this interface is in nanoseconds. Before SNTP has
// established UTC, nowUtcNs() returns the monotonic timer and callers record
// the "monotonic" base in metadata.

namespace time_sync {

constexpr int64_t kBoundaryNs = 500'000'000LL;
constexpr int64_t kUnixEpochValidSec = 1'577'836'800LL;  // 2020-01-01

int64_t nowMonoNs();
bool utcValid();
int64_t nowUtcNs();
bool setUtcNs(int64_t utc_ns);

// First 500 ms boundary at or after t_ns (inclusive ceiling).
int64_t nextBoundaryNsAfter(int64_t t_ns);

// "YYYYMMDD" when UTC is valid, else "undated".
const char* sessionDateStamp(char* buffer, unsigned capacity);

}  // namespace time_sync

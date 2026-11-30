#include "time_sync.h"

#include <cstdio>
#include <ctime>
#include <sys/time.h>

#include "esp_timer.h"

namespace time_sync {

int64_t nowMonoNs() { return esp_timer_get_time() * 1000; }

bool utcValid() {
    struct timespec now = {};
    clock_gettime(CLOCK_REALTIME, &now);
    return now.tv_sec >= kUnixEpochValidSec;
}

int64_t nowUtcNs() {
    struct timespec now = {};
    clock_gettime(CLOCK_REALTIME, &now);
    if (now.tv_sec < kUnixEpochValidSec) return nowMonoNs();
    return static_cast<int64_t>(now.tv_sec) * 1'000'000'000LL + now.tv_nsec;
}

bool setUtcNs(int64_t utc_ns) {
    if (utc_ns <= 0) return false;
    struct timeval value = {};
    value.tv_sec = static_cast<time_t>(utc_ns / 1'000'000'000LL);
    value.tv_usec =
        static_cast<suseconds_t>((utc_ns % 1'000'000'000LL) / 1000);
    return settimeofday(&value, nullptr) == 0;
}

int64_t nextBoundaryNsAfter(int64_t t_ns) {
    return (t_ns + kBoundaryNs - 1) / kBoundaryNs * kBoundaryNs;
}

const char* sessionDateStamp(char* buffer, unsigned capacity) {
    if (utcValid()) {
        const time_t seconds =
            static_cast<time_t>(nowUtcNs() / 1'000'000'000LL);
        struct tm utc = {};
        gmtime_r(&seconds, &utc);
        if (strftime(buffer, capacity, "%Y%m%d", &utc) > 0) return buffer;
    }
    std::snprintf(buffer, capacity, "undated");
    return buffer;
}

}  // namespace time_sync

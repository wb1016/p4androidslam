#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "storage/sd_test_plan.h"

namespace {

void expect(bool condition, const char* message) {
    if (!condition) {
        std::printf("FAILED: %s\n", message);
        std::exit(1);
    }
}

}  // namespace

int main() {
    sd_test::Plan plan;
    const char* error = sd_test::makePlan(32, 32, &plan);
    expect(error == nullptr, "valid plan accepted");
    expect(plan.chunk_bytes == 32 * 1024, "chunk bytes");
    expect(plan.chunk_count == 1024, "chunk count");
    expect(plan.megabytes == 32, "megabytes");

    expect(sd_test::makePlan(0, 32, &plan) != nullptr, "zero MB rejected");
    expect(sd_test::makePlan(513, 32, &plan) != nullptr, "too many MB rejected");
    expect(sd_test::makePlan(32, 3, &plan) != nullptr, "small chunk rejected");
    expect(sd_test::makePlan(32, 1025, &plan) != nullptr,
           "large chunk rejected");
    expect(sd_test::makePlan(32, 30, &plan) != nullptr,
           "unaligned chunk rejected");
    expect(sd_test::makePlan(512, 4, &plan) != nullptr,
           "too many chunks rejected");

    uint32_t values[100];
    for (uint32_t i = 0; i < 100; ++i) values[i] = i + 1;
    expect(sd_test::percentileUs(values, 100, 0) == 1, "p0");
    expect(sd_test::percentileUs(values, 100, 50) == 50, "p50");
    expect(sd_test::percentileUs(values, 100, 99) == 99, "p99");
    expect(sd_test::percentileUs(values, 100, 100) == 100, "p100");
    expect(sd_test::percentileUs(nullptr, 0, 50) == 0, "empty percentile");

    uint32_t small[] = {7, 11, 19};
    expect(sd_test::percentileUs(small, 3, 50) == 11, "nearest-rank p50");
    expect(sd_test::percentileUs(small, 3, 99) == 19, "nearest-rank p99");

    expect(sd_test::kSessionBytesPerSecond == 121600,
           "session load calculation");

    std::printf("sd_test_plan: ok\n");
    return 0;
}

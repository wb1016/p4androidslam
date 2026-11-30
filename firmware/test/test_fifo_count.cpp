#include <cstdint>
#include <cstdio>
#include <cstdlib>

#include "imu/fifo_count.h"

int main() {
    bool invalid = true;

    const size_t full = imu::parseIcmFifoCount(0x9B, 0x01, &invalid);
    if (full != 411 || invalid) {
        std::printf("411 packets parsed incorrectly: %zu invalid=%d\n", full,
                    invalid);
        return 1;
    }

    if (imu::parseIcmFifoCount(0xFF, 0x01, &invalid) != 511 || invalid) {
        std::printf("511 packets should be accepted\n");
        return 1;
    }

    if (imu::parseIcmFifoCount(0x00, 0x02, &invalid) != 0 || !invalid) {
        std::printf("512 packets must be rejected\n");
        return 1;
    }

    if (imu::parseIcmFifoCount(0x96, 0x00, &invalid) != 150 || invalid) {
        std::printf("150 packets parsed incorrectly\n");
        return 1;
    }

    // Low byte first is the whole point: swapping these must change the count.
    if (imu::parseIcmFifoCount(0x01, 0x00, nullptr) != 1) {
        std::printf("low/high byte order is wrong\n");
        return 1;
    }
    if (imu::parseIcmFifoCount(0x00, 0x01, nullptr) != 256) {
        std::printf("swapped byte order should produce 256\n");
        return 1;
    }

    std::printf("fifo_count: ok\n");
    return 0;
}

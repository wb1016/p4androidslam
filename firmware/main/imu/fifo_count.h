#pragma once

// Parsing of the ICM-45686 FIFO count register pair. The device defaults to
// little-endian data, so the byte at register 0x12 is the low byte and 0x13 is
// the high byte even though the register-map table describes the big-endian
// representation. The two bytes are combined here once, in one place.

#include <cstddef>
#include <cstdint>

namespace imu {

// The FIFO is 8 KiB. A 20-byte record gives 409 packets on paper, but silicon
// has been observed to report 411 when full. 512 is the first count that no
// legal record size can produce, so it rejects garbage without rejecting a
// genuinely full FIFO.
constexpr size_t kIcmFifoImpossibleCount = 512;

inline size_t parseIcmFifoCount(uint8_t low_byte, uint8_t high_byte,
                                bool* out_of_range = nullptr) {
    const size_t packets = (static_cast<size_t>(high_byte) << 8) | low_byte;
    const bool invalid = packets >= kIcmFifoImpossibleCount;
    if (out_of_range) *out_of_range = invalid;
    return invalid ? 0 : packets;
}

}  // namespace imu

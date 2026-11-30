#pragma once

#include <cstddef>
#include <cstdint>

// RFC 4330 / RFC 5905 client packet handling and four-timestamp clock math.
// This layer is pure so the wire format, conversion, and offset arithmetic can
// be tested without a network or an ESP-IDF target.

namespace sntp {

constexpr size_t kPacketSize = 48;
constexpr int64_t kNtpEpochOffsetSec = 2'208'988'800LL;
constexpr int64_t kNanosecondsPerSecond = 1'000'000'000LL;
constexpr int64_t kMaxReasonableRttNs = 2'000'000'000LL;

bool ntpToUnixNs(uint64_t ntp, int64_t* out_ns);
uint64_t unixNsToNtp(int64_t unix_ns);
void buildRequest(uint8_t packet[kPacketSize], uint64_t nonce);

struct Response {
    uint8_t leap = 0;
    uint8_t version = 0;
    uint8_t mode = 0;
    uint8_t stratum = 0;
    int8_t poll = 0;
    int8_t precision = 0;
    uint32_t root_delay_fixed = 0;
    uint32_t root_dispersion_fixed = 0;
    uint32_t reference_id = 0;
    uint64_t originate_ntp = 0;
    int64_t reference_ns = 0;
    int64_t receive_ns = 0;
    int64_t transmit_ns = 0;
};

bool parseResponse(const uint8_t packet[kPacketSize], uint64_t request_nonce,
                   Response* out, const char** error);

struct Sample {
    bool valid = false;
    int64_t offset_ns = 0;
    int64_t rtt_ns = 0;
};

Sample computeSample(int64_t t1_send_ns, int64_t t2_receive_ns,
                     int64_t t3_transmit_ns, int64_t t4_receive_ns);

}  // namespace sntp

#include "sntp_packet.h"

#include <cstring>

namespace sntp {
namespace {

uint32_t readBig32(const uint8_t* p) {
    return (static_cast<uint32_t>(p[0]) << 24) |
           (static_cast<uint32_t>(p[1]) << 16) |
           (static_cast<uint32_t>(p[2]) << 8) |
           static_cast<uint32_t>(p[3]);
}

uint64_t readBig64(const uint8_t* p) {
    return (static_cast<uint64_t>(readBig32(p)) << 32) |
           static_cast<uint64_t>(readBig32(p + 4));
}

void writeBig32(uint8_t* p, uint32_t value) {
    p[0] = static_cast<uint8_t>(value >> 24);
    p[1] = static_cast<uint8_t>(value >> 16);
    p[2] = static_cast<uint8_t>(value >> 8);
    p[3] = static_cast<uint8_t>(value);
}

void writeBig64(uint8_t* p, uint64_t value) {
    writeBig32(p, static_cast<uint32_t>(value >> 32));
    writeBig32(p + 4, static_cast<uint32_t>(value));
}

}  // namespace

bool ntpToUnixNs(uint64_t ntp, int64_t* out_ns) {
    if (!out_ns) return false;
    const uint64_t seconds = ntp >> 32;
    const uint64_t fraction = ntp & 0xFFFFFFFFULL;
    if (seconds == 0 && fraction == 0) return false;

    int64_t unix_seconds = static_cast<int64_t>(seconds) - kNtpEpochOffsetSec;
    if (unix_seconds < 0) unix_seconds += (1LL << 32);  // 2036 era wrap

    const int64_t fraction_ns =
        static_cast<int64_t>((fraction * static_cast<uint64_t>(
                                                        kNanosecondsPerSecond)) >>
                             32);
    const int64_t total = unix_seconds * kNanosecondsPerSecond + fraction_ns;
    if (total <= 0) return false;
    *out_ns = total;
    return true;
}

uint64_t unixNsToNtp(int64_t unix_ns) {
    if (unix_ns <= 0) return 0;
    const int64_t seconds = unix_ns / kNanosecondsPerSecond;
    const int64_t remainder = unix_ns % kNanosecondsPerSecond;
    if (seconds < 0) return 0;
    const uint64_t ntp_seconds =
        (static_cast<uint64_t>(seconds) +
         static_cast<uint64_t>(kNtpEpochOffsetSec)) &
        0xFFFFFFFFULL;
    const uint64_t fraction =
        (static_cast<uint64_t>(remainder) << 32) /
        static_cast<uint64_t>(kNanosecondsPerSecond);
    return (ntp_seconds << 32) | fraction;
}

void buildRequest(uint8_t packet[kPacketSize], uint64_t nonce) {
    std::memset(packet, 0, kPacketSize);
    packet[0] = static_cast<uint8_t>((4 << 3) | 3);  // version 4, client mode
    packet[2] = 6;                                   // poll interval
    packet[3] = 0xEC;                                // precision -20
    writeBig64(packet + 40, nonce);
}

bool parseResponse(const uint8_t packet[kPacketSize], uint64_t request_nonce,
                   Response* out, const char** error) {
    auto reject = [error](const char* reason) {
        if (error) *error = reason;
        return false;
    };
    if (!packet || !out) return reject("null packet");
    if (error) *error = nullptr;

    const uint8_t leap = static_cast<uint8_t>(packet[0] >> 6);
    const uint8_t version = static_cast<uint8_t>((packet[0] >> 3) & 0x07);
    const uint8_t mode = static_cast<uint8_t>(packet[0] & 0x07);
    if (mode != 4) return reject("not a server response");
    if (version != 3 && version != 4) return reject("unsupported NTP version");
    if (leap == 3) return reject("server clock is not synchronized");

    const uint8_t stratum = packet[1];
    if (stratum == 0) return reject("server rejected the request");
    if (stratum > 15) return reject("server is not synchronized");

    const uint64_t originate = readBig64(packet + 24);
    if (originate != request_nonce) return reject("originate mismatch");

    const uint64_t reference_ntp = readBig64(packet + 16);
    const uint64_t receive_ntp = readBig64(packet + 32);
    const uint64_t transmit_ntp = readBig64(packet + 40);
    if (receive_ntp == 0 || transmit_ntp == 0) {
        return reject("zero server timestamp");
    }

    Response response;
    response.leap = leap;
    response.version = version;
    response.mode = mode;
    response.stratum = stratum;
    response.poll = static_cast<int8_t>(packet[2]);
    response.precision = static_cast<int8_t>(packet[3]);
    response.root_delay_fixed = readBig32(packet + 4);
    response.root_dispersion_fixed = readBig32(packet + 8);
    response.reference_id = readBig32(packet + 12);
    response.originate_ntp = originate;
    if (!ntpToUnixNs(reference_ntp, &response.reference_ns)) {
        response.reference_ns = 0;
    }
    if (!ntpToUnixNs(receive_ntp, &response.receive_ns)) {
        return reject("unrepresentable receive timestamp");
    }
    if (!ntpToUnixNs(transmit_ntp, &response.transmit_ns)) {
        return reject("unrepresentable transmit timestamp");
    }
    *out = response;
    return true;
}

Sample computeSample(int64_t t1_send_ns, int64_t t2_receive_ns,
                     int64_t t3_transmit_ns, int64_t t4_receive_ns) {
    Sample sample;
    const int64_t server_to_local = t2_receive_ns - t1_send_ns;
    const int64_t local_to_server = t3_transmit_ns - t4_receive_ns;
    const int64_t rtt = (t4_receive_ns - t1_send_ns) -
                        (t3_transmit_ns - t2_receive_ns);
    if (rtt < 0 || rtt > kMaxReasonableRttNs) return sample;
    sample.offset_ns = (server_to_local + local_to_server) / 2;
    sample.rtt_ns = rtt;
    sample.valid = true;
    return sample;
}

}  // namespace sntp

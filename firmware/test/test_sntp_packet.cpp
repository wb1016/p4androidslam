#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>

#include "sync/sntp_packet.h"

namespace {

void expect(bool condition, const char* message) {
    if (!condition) {
        std::printf("FAILED: %s\n", message);
        std::exit(1);
    }
}

void writeBig64(uint8_t* p, uint64_t value) {
    for (int i = 0; i < 8; ++i) {
        p[i] = static_cast<uint8_t>(value >> (56 - 8 * i));
    }
}

}  // namespace

int main() {
    const int64_t unix_ns = 1'700'000'000'123'456'789LL;
    const uint64_t ntp = sntp::unixNsToNtp(unix_ns);
    int64_t round_trip = 0;
    expect(sntp::ntpToUnixNs(ntp, &round_trip), "NTP conversion succeeds");
    expect(round_trip >= unix_ns - 2 && round_trip <= unix_ns + 2,
           "NTP round trip is sub-nanosecond-ish");

    expect(!sntp::ntpToUnixNs(0, &round_trip), "zero NTP is rejected");
    expect(!sntp::ntpToUnixNs(0, nullptr), "null output is rejected");
    expect(sntp::unixNsToNtp(0) == 0, "zero Unix maps to zero NTP");

    int64_t rollover_ns = 0;
    expect(sntp::ntpToUnixNs((1ULL << 32) | 0x80000000ULL, &rollover_ns),
           "2036 rollover timestamp is representable");
    const time_t seconds = static_cast<time_t>(rollover_ns / 1'000'000'000LL);
    struct tm utc = {};
    gmtime_r(&seconds, &utc);
    expect(utc.tm_year + 1900 >= 2036, "rollover lands after 2035");

    uint8_t request[sntp::kPacketSize];
    const uint64_t nonce = 0x1122334455667788ULL;
    sntp::buildRequest(request, nonce);
    expect(request[0] == 0x23, "request header is LI=0 VN=4 mode=3");
    expect(request[2] == 6, "request poll");
    expect(request[3] == 0xEC, "request precision");
    uint64_t transmitted = 0;
    for (int i = 0; i < 8; ++i) transmitted = (transmitted << 8) | request[40 + i];
    expect(transmitted == nonce, "nonce in transmit timestamp");

    uint8_t reply[sntp::kPacketSize] = {};
    reply[0] = 0x24;  // LI=0, VN=4, mode=4
    reply[1] = 1;     // stratum 1
    writeBig64(reply + 16, sntp::unixNsToNtp(round_trip - 1'000'000));
    writeBig64(reply + 24, nonce);
    writeBig64(reply + 32, sntp::unixNsToNtp(round_trip + 1'000'000));
    writeBig64(reply + 40, sntp::unixNsToNtp(round_trip + 2'000'000));

    sntp::Response response;
    const char* error = nullptr;
    expect(sntp::parseResponse(reply, nonce, &response, &error),
           "valid response parses");
    expect(response.mode == 4, "response mode");
    expect(response.version == 4, "response version");
    expect(response.stratum == 1, "response stratum");
    expect(response.originate_ntp == nonce, "response originate");
    expect(std::llabs(response.receive_ns - (round_trip + 1'000'000)) <= 2,
           "response receive conversion");
    expect(std::llabs(response.transmit_ns - (round_trip + 2'000'000)) <= 2,
           "response transmit conversion");

    uint8_t bad[sntp::kPacketSize];
    std::memcpy(bad, reply, sizeof(bad));
    bad[0] = 0x23;  // mode 3
    expect(!sntp::parseResponse(bad, nonce, &response, &error),
           "client mode response rejected");

    std::memcpy(bad, reply, sizeof(bad));
    bad[0] = 0xE4;  // LI=3
    expect(!sntp::parseResponse(bad, nonce, &response, &error),
           "alarm response rejected");

    std::memcpy(bad, reply, sizeof(bad));
    bad[1] = 0;
    expect(!sntp::parseResponse(bad, nonce, &response, &error),
           "kiss-o-death rejected");

    std::memcpy(bad, reply, sizeof(bad));
    expect(!sntp::parseResponse(bad, nonce + 1, &response, &error),
           "originate mismatch rejected");

    std::memcpy(bad, reply, sizeof(bad));
    std::memset(bad + 32, 0, 8);
    expect(!sntp::parseResponse(bad, nonce, &response, &error),
           "zero receive timestamp rejected");

    const sntp::Sample sample =
        sntp::computeSample(1'000'000'000, 2'000'000'000,
                            2'100'000'000, 1'200'000'000);
    expect(sample.valid, "sample is valid");
    expect(sample.offset_ns == 950'000'000, "offset arithmetic");
    expect(sample.rtt_ns == 100'000'000, "rtt arithmetic");

    const sntp::Sample backwards =
        sntp::computeSample(100, 200, 300, 150);
    expect(!backwards.valid, "negative RTT rejected");

    const sntp::Sample too_slow =
        sntp::computeSample(0, 0, 0, 3'000'000'000);
    expect(!too_slow.valid, "excessive RTT rejected");

    std::printf("sntp_packet: ok\n");
    return 0;
}

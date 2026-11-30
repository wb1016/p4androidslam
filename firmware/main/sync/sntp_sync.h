#pragma once

#include <cstdint>

// Optional one-shot SNTP synchronization over the ESP32-C6 link. NTP supplies
// a UTC seed and QA provenance; acoustic and gyro alignment remain the precise
// mechanisms. No clock step is allowed once the board has started using the
// current time base for a session boundary.

namespace sntp_sync {

struct Status {
    bool enabled = false;
    bool wifi_connected = false;
    bool synced = false;
    bool step_performed = false;
    int64_t offset_ns = 0;
    int64_t rtt_ns = 0;
    int64_t last_sync_utc_ns = 0;
    int64_t last_sync_uptime_ns = 0;
    uint32_t attempts = 0;
    uint32_t failures = 0;
    uint32_t samples = 0;
    char state[48] = "not-started";
    char detail[96] = "";
    char ssid[33] = "";
    char ip[16] = "";
    char server[64] = "";
};

Status syncOnce(bool force = false);
Status status();
void printStatus();
void setUnavailable(const char* state, const char* detail);
void setStepLocked(bool locked);
bool stepLocked();

}  // namespace sntp_sync

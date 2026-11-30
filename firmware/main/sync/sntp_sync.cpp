#include "sntp_sync.h"

#include <atomic>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <mutex>

#include "esp_err.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_random.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "lwip/netdb.h"
#include "lwip/sockets.h"
#include "sdkconfig.h"
#include "sync/sntp_packet.h"
#include "sync/time_sync.h"

#ifndef CONFIG_RECORDER_WIFI_SSID
#define CONFIG_RECORDER_WIFI_SSID ""
#endif
#ifndef CONFIG_RECORDER_WIFI_PASSWORD
#define CONFIG_RECORDER_WIFI_PASSWORD ""
#endif
#ifndef CONFIG_RECORDER_WIFI_MAX_RETRY
#define CONFIG_RECORDER_WIFI_MAX_RETRY 5
#endif
#ifndef CONFIG_RECORDER_WIFI_CONNECT_TIMEOUT_MS
#define CONFIG_RECORDER_WIFI_CONNECT_TIMEOUT_MS 8000
#endif
#ifndef CONFIG_RECORDER_SNTP_SERVER
#define CONFIG_RECORDER_SNTP_SERVER "pool.ntp.org"
#endif
#ifndef CONFIG_RECORDER_SNTP_FALLBACK_SERVER
#define CONFIG_RECORDER_SNTP_FALLBACK_SERVER "time.google.com"
#endif
#ifndef CONFIG_RECORDER_SNTP_ATTEMPTS
#define CONFIG_RECORDER_SNTP_ATTEMPTS 3
#endif
#ifndef CONFIG_RECORDER_SNTP_TIMEOUT_MS
#define CONFIG_RECORDER_SNTP_TIMEOUT_MS 1000
#endif

namespace sntp_sync {
namespace {

#ifdef CONFIG_RECORDER_WIFI_ENABLED
constexpr bool kFeatureEnabled = true;
#else
constexpr bool kFeatureEnabled = false;
#endif

constexpr int kMaxWifiRetries = CONFIG_RECORDER_WIFI_MAX_RETRY;
constexpr int kWifiConnectTimeoutMs = CONFIG_RECORDER_WIFI_CONNECT_TIMEOUT_MS;
constexpr int kSntpAttempts = CONFIG_RECORDER_SNTP_ATTEMPTS;
constexpr int kSntpTimeoutMs = CONFIG_RECORDER_SNTP_TIMEOUT_MS;
constexpr uint16_t kNtpPort = 123;
constexpr EventBits_t kConnectedBit = BIT0;
constexpr EventBits_t kFailedBit = BIT1;

const char* kSsid = CONFIG_RECORDER_WIFI_SSID;
const char* kPassword = CONFIG_RECORDER_WIFI_PASSWORD;

EventGroupHandle_t s_events = nullptr;
std::atomic<int> s_retry{0};
std::atomic<bool> s_wifi_initialized{false};
std::atomic<bool> s_wifi_started{false};
esp_netif_t* s_netif = nullptr;

std::mutex s_status_mutex;
Status s_status;
std::atomic<bool> s_busy{false};
std::atomic<bool> s_step_locked{false};
std::atomic<bool> s_unavailable{false};
std::mutex s_step_mutex;

bool configured() { return kFeatureEnabled && kSsid[0] != '\0'; }

void setState(const char* state, const char* detail = nullptr) {
    std::lock_guard<std::mutex> lock(s_status_mutex);
    std::snprintf(s_status.state, sizeof(s_status.state), "%s",
                  state ? state : "");
    if (detail) {
        std::snprintf(s_status.detail, sizeof(s_status.detail), "%s", detail);
    }
}

void setWifiConnected(bool connected, const char* ip = nullptr) {
    std::lock_guard<std::mutex> lock(s_status_mutex);
    s_status.wifi_connected = connected;
    if (ip) std::snprintf(s_status.ip, sizeof(s_status.ip), "%s", ip);
    if (!connected) s_status.ip[0] = '\0';
}

void countAttempt() {
    std::lock_guard<std::mutex> lock(s_status_mutex);
    ++s_status.attempts;
}

void countSample() {
    std::lock_guard<std::mutex> lock(s_status_mutex);
    ++s_status.samples;
}

void countFailure(const char* detail) {
    {
        std::lock_guard<std::mutex> lock(s_status_mutex);
        ++s_status.failures;
        if (detail) {
            std::snprintf(s_status.detail, sizeof(s_status.detail), "%s", detail);
        }
    }
    if (detail) std::printf("[ntp] request failed: %s\n", detail);
}

void selectServer(const char* server) {
    std::lock_guard<std::mutex> lock(s_status_mutex);
    std::snprintf(s_status.server, sizeof(s_status.server), "%s",
                  server ? server : "");
}

void wifiEventHandler(void*, esp_event_base_t base, int32_t id, void* data) {
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
        return;
    }
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        setWifiConnected(false);
        const int retry = s_retry.load();
        if (!s_step_locked.load() && retry < kMaxWifiRetries) {
            s_retry.store(retry + 1);
            esp_wifi_connect();
        } else if (s_events) {
            xEventGroupSetBits(s_events, kFailedBit);
        }
        return;
    }
    if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const auto* event = static_cast<const ip_event_got_ip_t*>(data);
        char ip[16];
        std::snprintf(ip, sizeof(ip), IPSTR, IP2STR(&event->ip_info.ip));
        s_retry.store(0);
        setWifiConnected(true, ip);
        if (s_events) xEventGroupSetBits(s_events, kConnectedBit);
    }
}

bool ensureWifi() {
    if (!configured()) {
        setState("disabled", "no Wi-Fi SSID configured");
        return false;
    }
    {
        std::lock_guard<std::mutex> lock(s_status_mutex);
        if (s_status.wifi_connected) return true;
    }

    if (!s_wifi_initialized.load()) {
        if (!s_events) {
            s_events = xEventGroupCreate();
            if (!s_events) {
                setState("wifi-init-failed", "event group allocation failed");
                return false;
            }
        }
        esp_err_t error = esp_netif_init();
        if (error != ESP_OK && error != ESP_ERR_INVALID_STATE) {
            setState("wifi-init-failed", esp_err_to_name(error));
            return false;
        }
        error = esp_event_loop_create_default();
        if (error != ESP_OK && error != ESP_ERR_INVALID_STATE) {
            setState("wifi-init-failed", esp_err_to_name(error));
            return false;
        }
        if (!s_netif) {
            s_netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
            if (!s_netif) s_netif = esp_netif_create_default_wifi_sta();
            if (!s_netif) {
                setState("wifi-init-failed", "station netif creation failed");
                return false;
            }
        }

        wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
        error = esp_wifi_init(&init);
        if (error != ESP_OK) {
            setState("wifi-init-failed", esp_err_to_name(error));
            return false;
        }
        esp_event_handler_instance_t wifi_handler = nullptr;
        esp_event_handler_instance_t ip_handler = nullptr;
        error = esp_event_handler_instance_register(
            WIFI_EVENT, ESP_EVENT_ANY_ID, &wifiEventHandler, nullptr,
            &wifi_handler);
        if (error == ESP_OK) {
            error = esp_event_handler_instance_register(
                IP_EVENT, IP_EVENT_STA_GOT_IP, &wifiEventHandler, nullptr,
                &ip_handler);
        }
        if (error != ESP_OK) {
            setState("wifi-init-failed", esp_err_to_name(error));
            return false;
        }
        esp_wifi_set_ps(WIFI_PS_NONE);
        s_wifi_initialized.store(true);
    }

    if (!s_wifi_started.load()) {
        wifi_config_t config = {};
        std::snprintf(reinterpret_cast<char*>(config.sta.ssid),
                      sizeof(config.sta.ssid), "%s", kSsid);
        std::snprintf(reinterpret_cast<char*>(config.sta.password),
                      sizeof(config.sta.password), "%s", kPassword);
        config.sta.threshold.authmode =
            kPassword[0] ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
        config.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;

        esp_err_t error = esp_wifi_set_mode(WIFI_MODE_STA);
        if (error == ESP_OK) error = esp_wifi_set_config(WIFI_IF_STA, &config);
        if (error == ESP_OK) error = esp_wifi_start();
        if (error != ESP_OK) {
            setState("wifi-init-failed", esp_err_to_name(error));
            return false;
        }
        s_wifi_started.store(true);
    } else {
        xEventGroupClearBits(s_events, kConnectedBit | kFailedBit);
        s_retry.store(0);
        esp_wifi_connect();
    }

    setState("connecting");
    const EventBits_t bits =
        xEventGroupWaitBits(s_events, kConnectedBit | kFailedBit, pdFALSE,
                            pdFALSE, pdMS_TO_TICKS(kWifiConnectTimeoutMs));
    {
        std::lock_guard<std::mutex> lock(s_status_mutex);
        if ((bits & kConnectedBit) && s_status.wifi_connected) return true;
    }
    setState("wifi-timeout", "association or DHCP did not complete");
    return false;
}

bool resolveServer(const char* server, sockaddr_in* address) {
    addrinfo hints = {};
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_DGRAM;
    addrinfo* result = nullptr;
    if (getaddrinfo(server, "123", &hints, &result) != 0 || !result) {
        if (result) freeaddrinfo(result);
        return false;
    }
    std::memcpy(address, result->ai_addr, sizeof(sockaddr_in));
    address->sin_port = htons(kNtpPort);
    freeaddrinfo(result);
    return true;
}

bool queryServer(const char* server, sntp::Sample* best,
                 sntp::Response* best_response) {
    sockaddr_in address = {};
    if (!resolveServer(server, &address)) {
        countFailure("DNS resolution failed");
        return false;
    }

    for (int attempt = 0; attempt < kSntpAttempts; ++attempt) {
        const int socket_fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if (socket_fd < 0) {
            countFailure("UDP socket creation failed");
            return false;
        }
        timeval timeout = {};
        timeout.tv_sec = kSntpTimeoutMs / 1000;
        timeout.tv_usec = (kSntpTimeoutMs % 1000) * 1000;
        if (setsockopt(socket_fd, SOL_SOCKET, SO_RCVTIMEO, &timeout,
                       sizeof(timeout)) != 0 ||
            setsockopt(socket_fd, SOL_SOCKET, SO_SNDTIMEO, &timeout,
                       sizeof(timeout)) != 0) {
            close(socket_fd);
            countFailure("socket timeout setup failed");
            return false;
        }
        if (connect(socket_fd, reinterpret_cast<const sockaddr*>(&address),
                    sizeof(address)) != 0) {
            close(socket_fd);
            countFailure("UDP connect failed");
            continue;
        }

        uint64_t nonce = sntp::unixNsToNtp(time_sync::nowUtcNs());
        if (nonce == 0) {
            nonce = (static_cast<uint64_t>(esp_random()) << 32) | esp_random();
        }
        uint8_t request[sntp::kPacketSize];
        sntp::buildRequest(request, nonce);
        countAttempt();
        const int64_t sent_ns = time_sync::nowUtcNs();
        if (send(socket_fd, request, sizeof(request), 0) !=
            static_cast<ssize_t>(sizeof(request))) {
            close(socket_fd);
            countFailure("send failed");
            continue;
        }

        uint8_t reply[sntp::kPacketSize] = {};
        const int received = recv(socket_fd, reply, sizeof(reply), 0);
        const int64_t received_ns = time_sync::nowUtcNs();
        close(socket_fd);

        if (received < static_cast<int>(sizeof(reply))) {
            countFailure("request timed out");
            continue;
        }
        sntp::Response response;
        const char* error = nullptr;
        if (!sntp::parseResponse(reply, nonce, &response, &error)) {
            countFailure(error ? error : "invalid reply");
            continue;
        }
        const sntp::Sample sample = sntp::computeSample(
            sent_ns, response.receive_ns, response.transmit_ns, received_ns);
        if (!sample.valid) {
            countFailure("implausible round trip");
            continue;
        }
        countSample();
        if (!best->valid || sample.rtt_ns < best->rtt_ns) {
            *best = sample;
            *best_response = response;
        }
    }
    return best->valid;
}

bool targetIsSane(int64_t utc_ns) {
    return utc_ns > 1'577'836'800LL * sntp::kNanosecondsPerSecond &&
           utc_ns < 4'102'444'800LL * sntp::kNanosecondsPerSecond;
}

const char* formatUtc(int64_t utc_ns, char* buffer, size_t capacity) {
    if (utc_ns <= 0) return "-";
    const time_t seconds =
        static_cast<time_t>(utc_ns / sntp::kNanosecondsPerSecond);
    struct tm utc = {};
    if (!gmtime_r(&seconds, &utc)) return "-";
    if (strftime(buffer, capacity, "%Y-%m-%dT%H:%M:%SZ", &utc) == 0) return "-";
    return buffer;
}

}  // namespace

Status status() {
    std::lock_guard<std::mutex> lock(s_status_mutex);
    return s_status;
}

void setStepLocked(bool locked) {
    std::lock_guard<std::mutex> lock(s_step_mutex);
    s_step_locked.store(locked);
}

bool stepLocked() { return s_step_locked.load(); }

Status syncOnce(bool force) {
    if (s_busy.exchange(true)) {
        std::printf("[ntp] another sync is already running\n");
        return status();
    }
    if (s_unavailable.load()) {
        s_busy.store(false);
        return status();
    }

    {
        std::lock_guard<std::mutex> lock(s_status_mutex);
        s_status.enabled = configured();
    }
    if (!configured()) {
        setState("disabled", "no Wi-Fi SSID configured");
        s_busy.store(false);
        return status();
    }
    {
        std::lock_guard<std::mutex> lock(s_status_mutex);
        if (s_status.synced && !force) {
            s_busy.store(false);
            return s_status;
        }
        std::snprintf(s_status.ssid, sizeof(s_status.ssid), "%s", kSsid);
    }

    if (!ensureWifi()) {
        const Status current = status();
        std::printf("[ntp] not synced (%s: %s); keeping monotonic time\n",
                    current.state, current.detail);
        s_busy.store(false);
        return current;
    }
    {
        const Status current = status();
        std::printf("[ntp] Wi-Fi connected: ssid=\"%s\" ip=%s\n", current.ssid,
                    current.ip);
    }

    const char* servers[2] = {CONFIG_RECORDER_SNTP_SERVER,
                              CONFIG_RECORDER_SNTP_FALLBACK_SERVER};
    for (const char* server : servers) {
        if (!server || server[0] == '\0') continue;
        selectServer(server);
        setState("querying", server);

        sntp::Sample best;
        sntp::Response best_response;
        if (!queryServer(server, &best, &best_response)) continue;

        {
            std::lock_guard<std::mutex> step_lock(s_step_mutex);
            if (s_step_locked.load()) {
                setState("step-locked",
                         "clock step refused because the time base is locked");
                std::printf("[ntp] %s replied but the time base is locked\n",
                            server);
                s_busy.store(false);
                return status();
            }
            const int64_t target_ns = time_sync::nowUtcNs() + best.offset_ns;
            if (!targetIsSane(target_ns)) {
                countFailure("server time is outside 2020..2100");
                continue;
            }
            if (!time_sync::setUtcNs(target_ns)) {
                setState("apply-failed", "settimeofday failed");
                s_busy.store(false);
                return status();
            }
        }

        {
            std::lock_guard<std::mutex> lock(s_status_mutex);
            s_status.synced = true;
            s_status.step_performed = true;
            s_status.offset_ns = best.offset_ns;
            s_status.rtt_ns = best.rtt_ns;
            s_status.last_sync_utc_ns = time_sync::nowUtcNs();
            s_status.last_sync_uptime_ns = time_sync::nowMonoNs();
            std::snprintf(s_status.state, sizeof(s_status.state), "synced");
            std::snprintf(s_status.detail, sizeof(s_status.detail),
                          "stratum %u, %s", static_cast<unsigned>(best_response.stratum),
                          server);
        }
        const Status current = status();
        char utc[32];
        std::printf("[ntp] synced via %s: offset %+lld us, rtt %lld us, UTC %s\n",
                    server, static_cast<long long>(current.offset_ns / 1000),
                    static_cast<long long>(current.rtt_ns / 1000),
                    formatUtc(current.last_sync_utc_ns, utc, sizeof(utc)));
        s_busy.store(false);
        return current;
    }

    setState("sntp-failed", "no server returned a usable sample");
    std::printf("[ntp] not synced; keeping the monotonic time base\n");
    s_busy.store(false);
    return status();
}

void printStatus() {
    const Status current = status();
    char utc[32];
    std::printf("[ntp] state=%s utc=%s wifi=%s enabled=%s\n", current.state,
                time_sync::utcValid() ? "yes" : "no",
                current.wifi_connected
                    ? (current.ip[0] ? current.ip : "connected")
                    : "no",
                current.enabled ? "yes" : "no");
    if (current.ssid[0]) {
        std::printf("[ntp] ssid=\"%s\" server=%s\n", current.ssid,
                    current.server);
    }
    std::printf(
        "[ntp] offset=%+lld us rtt=%lld us samples=%lu attempts=%lu failures=%lu\n",
        static_cast<long long>(current.offset_ns / 1000),
        static_cast<long long>(current.rtt_ns / 1000),
        static_cast<unsigned long>(current.samples),
        static_cast<unsigned long>(current.attempts),
        static_cast<unsigned long>(current.failures));
    std::printf("[ntp] last sync: %s (uptime %lld s)%s%s\n",
                formatUtc(current.last_sync_utc_ns, utc, sizeof(utc)),
                static_cast<long long>(current.last_sync_uptime_ns /
                                       sntp::kNanosecondsPerSecond),
                current.detail[0] ? ", " : "", current.detail);
}

void setUnavailable(const char* state, const char* detail) {
    s_unavailable.store(true);
    {
        std::lock_guard<std::mutex> lock(s_status_mutex);
        s_status.enabled = false;
        std::snprintf(s_status.state, sizeof(s_status.state), "%s",
                      state ? state : "unavailable");
        if (detail) {
            std::snprintf(s_status.detail, sizeof(s_status.detail), "%s",
                          detail);
        }
    }
    std::printf("[ntp] unavailable: %s (%s)\n", state ? state : "",
                detail ? detail : "");
}

}  // namespace sntp_sync

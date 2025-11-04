#pragma once

#include <cstddef>
#include <cstdint>

struct WiFiCredential {
    const char* ssid;
    const char* password;
};

constexpr WiFiCredential WIFI_CREDENTIALS[] = {
    {"RPMOLDOVA_EXT", "Mi22021987"},
    {"Mircea's Wi-Fi Network", "Mi22021987"},
};

constexpr std::size_t WIFI_CREDENTIAL_COUNT = sizeof(WIFI_CREDENTIALS) / sizeof(WiFiCredential);
constexpr std::uint32_t WIFI_CONNECT_TIMEOUT_MS = 15000;
constexpr std::uint32_t WIFI_RETRY_DELAY_MS = 5000;
constexpr std::uint8_t WIFI_MAX_RETRIES = 3;

constexpr int TIMEZONE_OFFSET_SECONDS = -5 * 60 * 60;

constexpr std::uint32_t POLL_INTERVAL_SECONDS = 60 * 60;
constexpr std::uint32_t RETRY_DELAY_SECONDS = 60;
constexpr std::uint8_t MAX_ATTEMPTS_PER_INTERVAL = 3;
constexpr std::uint32_t NOTIFY_TIMEOUT_MS = 15000;
constexpr std::uint32_t SLEEP_CHUNK_SECONDS = 10;

constexpr std::size_t LOG_BUFFER_SIZE = 100;
constexpr std::size_t MAX_HISTORY_ENTRIES = 24;
constexpr const char* HISTORY_CSV_PATH = "/history.csv";
constexpr std::size_t MAX_HISTORY_CSV_BYTES = 24u * 365u * 32u;

constexpr std::uint32_t WATCHDOG_TIMEOUT_SECONDS = 15;
constexpr const char* HOSTNAME_PREFIX = "radon";

constexpr const char* WIFI_CREDENTIAL_PATH = "/wifi_config.json";
constexpr const char* WIFI_CONFIG_AP_SSID = "RadonConfig";
constexpr const char* FAN_CONFIG_PATH = "/fan_config.json";
constexpr int FAN_RELAY_DEFAULT_PIN = 26;
constexpr float FAN_DEFAULT_THRESHOLD = 4.0f;
constexpr float FAN_HYSTERESIS = 0.1f;
constexpr int FAN_ALLOWED_PINS[] = {2, 4, 5, 12, 13, 14, 15, 16, 17, 18, 19, 21, 22, 23, 25, 26, 27, 32, 33};
constexpr std::size_t FAN_ALLOWED_PIN_COUNT = sizeof(FAN_ALLOWED_PINS) / sizeof(int);

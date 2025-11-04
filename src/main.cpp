#include <Arduino.h>
#include <WiFi.h>
#include <esp_task_wdt.h>
#include <esp_sleep.h>
#include <esp_wifi.h>
#include <LittleFS.h>
#include <FS.h>
#include <WebServer.h>
#include <ArduinoJson.h>

#include <algorithm>
#include <cstdarg>
#include <cstdio>
#include <ctime>
#include <deque>
#include <sstream>
#include <string>
#include <utility>
#include <vector>
#include <unordered_map>
#include <tuple>
#include <cstdlib>
#include <cstdint>
#include <climits>
#include <cmath>
#include <cctype>
#include <cstring>

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include "AppConfig.h"
#include "RadonBleClient.h"
#include "RadonTypes.h"

struct LogEntry {
    std::time_t ts;
    std::string message;
};

struct HistoryRow {
    std::string date;
    std::string time;
    std::string pci;
    std::string bq;
    bool placeholder = false;
    bool high = false;
};

static AppState gState;
static std::deque<LogEntry> gLogBuffer;
static SemaphoreHandle_t gStateMutex = nullptr;
static SemaphoreHandle_t gLogMutex = nullptr;
static SemaphoreHandle_t gBleMutex = nullptr;
static TaskHandle_t gPollerTaskHandle = nullptr;

static WebServer gServer(80);
static RadonBleClient gBleClient;
static bool gConfigMode = false;
static bool gWatchdogEnabled = false;
static float gFanThreshold = FAN_DEFAULT_THRESHOLD;
static bool gRelayState = false;
static int gFanRelayPin = FAN_RELAY_DEFAULT_PIN;
static int gLastRelayPin = -1;

static constexpr const char* HISTORY_CSV_HEADER = "Date,Time,pCi/L,Bq/m3\n";

struct StoredCredential {
    std::string ssid;
    std::string password;
};

void appendLog(const std::string& msg);
void appendLogf(const char* fmt, ...);
void feedWatchdog();
bool ensureFileSystem();
void loadHistoryFromFile();
void trimHistoryFile();
void appendHistoryCsv(const HistoryEntry& entry);
void updateStateWithReading(const RadonReading& reading, const char* sourceTag);
bool collectReading(RadonReading& reading, const char* context);
void pollerTask(void* param);
AppState snapshotState();
std::pair<std::string, std::string> formatDateTime(std::time_t ts);
std::string escapeHtml(const std::string& value);
std::string renderIndexHtml();
void handleRoot();
void handleApiCurrent();
void handleApiHistory();
void handleApiLogs();
void handleApiCurrentValue();
void handleApiReset();
void handleApiShutdown();
void handleHistoryCsv();
void configureMainRoutes();
void configureConfigRoutes();
bool connectToWiFi();
bool loadStoredCredential(StoredCredential& cred);
bool saveStoredCredential(const std::string& ssid, const std::string& password);
bool loadFanConfig();
bool saveFanConfig();
void updateRelayState(bool on);
void applyFanControl(float currentPci);
bool isValidRelayPin(int pin);
std::string availableRelayPinsCsv();
bool configureRelayPin(int pin, std::string& error);
void startConfigPortal();
void handleConfigRoot();
void handleConfigSubmit();
void handleApiFanStatus();
void handleApiFanThreshold();
void sendFanError(int statusCode, const std::string& message);
bool parseRelayPinString(const String& value, int& pinOut, std::string& error);
void addAvailablePins(ArduinoJson::JsonArray arr);
std::string chipDescriptor();
void syncTime();
String historyCsvLine(const HistoryEntry& entry);
std::vector<LogEntry> snapshotLogs();
std::vector<HistoryRow> buildHistoryRows(const std::vector<HistoryEntry>& history);
bool isShutdownRequested();

void appendLog(const std::string& msg) {
    const std::time_t now = std::time(nullptr);
    if (gLogMutex && xSemaphoreTakeRecursive(gLogMutex, portMAX_DELAY) == pdTRUE) {
        gLogBuffer.push_back({now, msg});
        while (gLogBuffer.size() > LOG_BUFFER_SIZE) {
            gLogBuffer.pop_front();
        }
        xSemaphoreGiveRecursive(gLogMutex);
    }
    Serial.print("[main] ");
    Serial.println(msg.c_str());
}

void appendLogf(const char* fmt, ...) {
    char buffer[256];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buffer, sizeof(buffer), fmt, args);
    va_end(args);
    appendLog(buffer);
}

void feedWatchdog() {
    if (gWatchdogEnabled) {
        esp_task_wdt_reset();
    }
}

bool ensureFileSystem() {
    if (LittleFS.begin(true)) {
        appendLog("LittleFS mounted");
        return true;
    }
    appendLog("LittleFS mount failed");
    return false;
}

int parseInt(const std::string& text, int defaultValue = -1) {
    if (text.empty()) {
        return defaultValue;
    }
    char* end = nullptr;
    long value = std::strtol(text.c_str(), &end, 10);
    if (end == text.c_str()) {
        return defaultValue;
    }
    return static_cast<int>(value);
}

float parseFloat(const std::string& text, float defaultValue = -1.0f) {
    if (text.empty()) {
        return defaultValue;
    }
    char* end = nullptr;
    float value = std::strtof(text.c_str(), &end);
    if (end == text.c_str()) {
        return defaultValue;
    }
    return value;
}

std::vector<std::string> splitCsvLine(const std::string& line) {
    std::vector<std::string> parts;
    std::stringstream ss(line);
    std::string item;
    while (std::getline(ss, item, ',')) {
        parts.push_back(item);
    }
    return parts;
}

bool loadStoredCredential(StoredCredential& cred) {
    if (!LittleFS.exists(WIFI_CREDENTIAL_PATH)) {
        return false;
    }
    File file = LittleFS.open(WIFI_CREDENTIAL_PATH, "r");
    if (!file) {
        appendLog("Failed to open stored Wi-Fi credential file");
        return false;
    }
    ArduinoJson::JsonDocument doc;
    DeserializationError err = deserializeJson(doc, file);
    file.close();
    if (err) {
        appendLogf("Stored credential parse failed: %s", err.c_str());
        return false;
    }
    const char* ssid = doc["ssid"];
    const char* password = doc["password"];
    if (!ssid || std::string(ssid).empty()) {
        appendLog("Stored credential missing SSID");
        return false;
    }
    cred.ssid = ssid;
    cred.password = password ? password : "";
    return true;
}

bool saveStoredCredential(const std::string& ssid, const std::string& password) {
    ArduinoJson::JsonDocument doc;
    doc["ssid"] = ssid.c_str();
    doc["password"] = password.c_str();
    File file = LittleFS.open(WIFI_CREDENTIAL_PATH, "w");
    if (!file) {
        appendLog("Failed to open Wi-Fi credential file for writing");
        return false;
    }
    if (serializeJson(doc, file) == 0) {
        appendLog("Failed to serialize Wi-Fi credential to file");
        file.close();
        return false;
    }
    file.close();
    appendLog("Stored Wi-Fi credential updated");
    return true;
}

bool loadFanConfig() {
    gFanThreshold = FAN_DEFAULT_THRESHOLD;
    gRelayState = false;
    gFanRelayPin = FAN_RELAY_DEFAULT_PIN;
    if (!LittleFS.exists(FAN_CONFIG_PATH)) {
        appendLog("Fan config file missing; using defaults");
        return false;
    }
    File file = LittleFS.open(FAN_CONFIG_PATH, "r");
    if (!file) {
        appendLog("Failed to open fan config file");
        return false;
    }
    ArduinoJson::JsonDocument doc;
    DeserializationError err = deserializeJson(doc, file);
    file.close();
    if (err) {
        appendLogf("Fan config parse failed: %s", err.c_str());
        return false;
    }
    if (!doc["threshold"].isNull()) {
        gFanThreshold = doc["threshold"].as<float>();
        if (gFanThreshold < 0.0f) {
            gFanThreshold = FAN_DEFAULT_THRESHOLD;
        }
    }
    if (!doc["relay_on"].isNull()) {
        gRelayState = doc["relay_on"].as<bool>();
    }
    if (!doc["relay_pin"].isNull()) {
        gFanRelayPin = doc["relay_pin"].as<int>();
    }
    if (!isValidRelayPin(gFanRelayPin)) {
        appendLogf("Stored relay pin %d invalid; defaulting to %d", gFanRelayPin, FAN_RELAY_DEFAULT_PIN);
        gFanRelayPin = FAN_RELAY_DEFAULT_PIN;
    }
    gLastRelayPin = -1;
    appendLogf("Loaded fan config threshold=%.2f relay=%d", gFanThreshold, gRelayState ? 1 : 0);
    return true;
}

bool saveFanConfig() {
    ArduinoJson::JsonDocument doc;
    doc["threshold"] = gFanThreshold;
    doc["relay_on"] = gRelayState;
    doc["relay_pin"] = gFanRelayPin;
    File file = LittleFS.open(FAN_CONFIG_PATH, "w");
    if (!file) {
        appendLog("Failed to open fan config file for writing");
        return false;
    }
    if (serializeJson(doc, file) == 0) {
        appendLog("Failed to write fan config");
        file.close();
        return false;
    }
    file.close();
    appendLogf("Fan config saved threshold=%.2f relay=%d pin=%d", gFanThreshold, gRelayState ? 1 : 0, gFanRelayPin);
    return true;
}

bool isValidRelayPin(int pin) {
    for (std::size_t i = 0; i < FAN_ALLOWED_PIN_COUNT; ++i) {
        if (FAN_ALLOWED_PINS[i] == pin) {
            return true;
        }
    }
    return false;
}

std::string availableRelayPinsCsv() {
    std::ostringstream oss;
    for (std::size_t i = 0; i < FAN_ALLOWED_PIN_COUNT; ++i) {
        if (i > 0) {
            oss << ", ";
        }
        oss << FAN_ALLOWED_PINS[i];
    }
    return oss.str();
}

bool configureRelayPin(int pin, std::string& error) {
    if (!isValidRelayPin(pin)) {
        std::ostringstream oss;
        oss << "GPIO " << pin << " is not valid. Available pins: " << availableRelayPinsCsv();
        error = oss.str();
        return false;
    }
    if (pin != gFanRelayPin) {
        if (gFanRelayPin >= 0) {
            digitalWrite(gFanRelayPin, LOW);
            pinMode(gFanRelayPin, INPUT);
        }
        gFanRelayPin = pin;
    }
    pinMode(gFanRelayPin, OUTPUT);
    digitalWrite(gFanRelayPin, gRelayState ? HIGH : LOW);
    gLastRelayPin = gFanRelayPin;
    appendLogf("Fan relay pin configured to GPIO %d", gFanRelayPin);
    return true;
}

bool parseRelayPinString(const String& value, int& pinOut, std::string& error) {
    String trimmed = value;
    trimmed.trim();
    if (trimmed.length() == 0) {
        error = "Relay pin must be provided.";
        return false;
    }
    for (std::size_t i = 0; i < static_cast<std::size_t>(trimmed.length()); ++i) {
        if (!std::isdigit(static_cast<unsigned char>(trimmed[i]))) {
            error = "Relay pin must contain digits only.";
            return false;
        }
    }
    long parsed = std::strtol(trimmed.c_str(), nullptr, 10);
    if (parsed < 0 || parsed > INT_MAX) {
        error = "Relay pin value is out of range.";
        return false;
    }
    pinOut = static_cast<int>(parsed);
    if (!isValidRelayPin(pinOut)) {
        std::ostringstream oss;
        oss << "GPIO " << pinOut << " is not valid. Available pins: " << availableRelayPinsCsv();
        error = oss.str();
        return false;
    }
    return true;
}

void addAvailablePins(ArduinoJson::JsonArray arr) {
    for (std::size_t i = 0; i < FAN_ALLOWED_PIN_COUNT; ++i) {
        arr.add(FAN_ALLOWED_PINS[i]);
    }
}

std::string chipDescriptor() {
    std::ostringstream oss;
    oss << ESP.getChipModel();
    int revision = ESP.getChipRevision();
    if (revision >= 0) {
        oss << " rev " << revision;
    }
    oss << " (" << ESP.getChipCores() << " cores)";
#ifdef ARDUINO_VARIANT
    oss << " / " << ARDUINO_VARIANT;
#endif
    return oss.str();
}

void sendFanError(int statusCode, const std::string& message) {
    ArduinoJson::JsonDocument doc;
    doc["error"] = message.c_str();
    doc["threshold"] = gFanThreshold;
    doc["hysteresis"] = FAN_HYSTERESIS;
    doc["relay_on"] = gRelayState;
    doc["relay_pin"] = gFanRelayPin;
    doc["chip_model"] = ESP.getChipModel();
    doc["chip_revision"] = ESP.getChipRevision();
#ifdef ARDUINO_VARIANT
    doc["arduino_variant"] = ARDUINO_VARIANT;
#endif
    std::string deviceDesc = chipDescriptor();
    doc["device"] = deviceDesc.c_str();
    auto pins = doc["available_pins"].to<ArduinoJson::JsonArray>();
    addAvailablePins(pins);
    std::string output;
    serializeJson(doc, output);
    gServer.send(statusCode, "application/json", output.c_str());
}

void updateRelayState(bool on) {
    if (on == gRelayState) {
        if (gFanRelayPin >= 0) {
            digitalWrite(gFanRelayPin, on ? HIGH : LOW);
        }
        return;
    }
    gRelayState = on;
    if (gFanRelayPin >= 0) {
        digitalWrite(gFanRelayPin, gRelayState ? HIGH : LOW);
    }
    appendLogf("Fan relay %s", gRelayState ? "ON" : "OFF");
    saveFanConfig();
}

void applyFanControl(float currentPci) {
    if (currentPci < 0.0f) {
        return;
    }
    bool desired = gRelayState;
    if (!gRelayState && currentPci >= gFanThreshold) {
        desired = true;
    } else if (gRelayState && currentPci <= gFanThreshold - FAN_HYSTERESIS) {
        desired = false;
    }
    updateRelayState(desired);
}

void loadHistoryFromFile() {
    if (!LittleFS.exists(HISTORY_CSV_PATH)) {
        appendLog("History file not found; starting fresh");
        return;
    }
    File file = LittleFS.open(HISTORY_CSV_PATH, "r");
    if (!file) {
        appendLog("Failed to open history file");
        return;
    }
    std::vector<HistoryEntry> entries;
    String header = file.readStringUntil('\n');
    while (file.available()) {
        String line = file.readStringUntil('\n');
        line.trim();
        if (line.isEmpty()) {
            continue;
        }
        const std::string lineStr = line.c_str();
        auto parts = splitCsvLine(lineStr);
        if (parts.size() < 4) {
            continue;
        }
        const std::string& date = parts[0];
        const std::string& time = parts[1];
        const int bq = parseInt(parts[3], -1);
        const float pci = parseFloat(parts[2], -1.0f);

        int year = 0, month = 0, day = 0, hour = 0, minute = 0;
        if (std::sscanf(date.c_str(), "%d-%d-%d", &year, &month, &day) != 3) {
            continue;
        }
        if (std::sscanf(time.c_str(), "%d:%d", &hour, &minute) != 2) {
            continue;
        }
        std::tm tm{};
        tm.tm_year = year - 1900;
        tm.tm_mon = month - 1;
        tm.tm_mday = day;
        tm.tm_hour = hour;
        tm.tm_min = minute;
        tm.tm_sec = 0;
        std::time_t ts = std::mktime(&tm);
        if (ts > TIMEZONE_OFFSET_SECONDS) {
            ts -= TIMEZONE_OFFSET_SECONDS;
        }

        HistoryEntry entry;
        entry.timestamp = ts;
        entry.bq = bq;
        entry.pci = pci;
        entries.push_back(entry);
    }
    file.close();
    std::sort(entries.begin(), entries.end(), [](const HistoryEntry& a, const HistoryEntry& b) {
        return a.timestamp < b.timestamp;
    });
    if (xSemaphoreTakeRecursive(gStateMutex, portMAX_DELAY) == pdTRUE) {
        gState.history = entries;
        if (gState.history.size() > MAX_HISTORY_ENTRIES) {
            gState.history.erase(gState.history.begin(),
                                 gState.history.begin() + (gState.history.size() - MAX_HISTORY_ENTRIES));
        }
        xSemaphoreGiveRecursive(gStateMutex);
    }
    appendLogf("Loaded %u history entries from disk", static_cast<unsigned>(entries.size()));
}

void trimHistoryFile() {
    File file = LittleFS.open(HISTORY_CSV_PATH, "r");
    if (!file) {
        return;
    }
    std::size_t size = file.size();
    if (size <= MAX_HISTORY_CSV_BYTES) {
        file.close();
        return;
    }

    std::vector<String> lines;
    while (file.available()) {
        lines.push_back(file.readStringUntil('\n'));
    }
    file.close();
    if (lines.empty()) {
        return;
    }
    String header = lines.front();
    std::vector<String> data(lines.begin() + 1, lines.end());

    std::size_t total = header.length() + 1;
    std::vector<String> kept;
    for (auto it = data.rbegin(); it != data.rend(); ++it) {
        total += it->length() + 1;
        if (total > MAX_HISTORY_CSV_BYTES) {
            break;
        }
        kept.push_back(*it);
    }
    std::reverse(kept.begin(), kept.end());

    file = LittleFS.open(HISTORY_CSV_PATH, "w");
    if (!file) {
        appendLog("Failed to trim history file (write open failed)");
        return;
    }
    file.print(header);
    if (!header.endsWith("\n")) {
        file.print('\n');
    }
    for (const auto& line : kept) {
        file.print(line);
        if (!line.endsWith("\n")) {
            file.print('\n');
        }
    }
    file.close();
    appendLogf("Trimmed history CSV to %u entries", static_cast<unsigned>(kept.size()));
}

String historyCsvLine(const HistoryEntry& entry) {
    if (entry.timestamp <= 0) {
        return "";
    }
    auto dt = formatDateTime(entry.timestamp);
    char pciBuffer[16];
    if (entry.pci < 0.0f) {
        pciBuffer[0] = '\0';
    } else {
        std::snprintf(pciBuffer, sizeof(pciBuffer), "%.2f", entry.pci);
    }
    char bqBuffer[16];
    if (entry.bq < 0) {
        bqBuffer[0] = '\0';
    } else {
        std::snprintf(bqBuffer, sizeof(bqBuffer), "%d", entry.bq);
    }
    std::string line = dt.first + "," + dt.second + "," + pciBuffer + "," + bqBuffer + "\n";
    return line.c_str();
}

void appendHistoryCsv(const HistoryEntry& entry) {
    if (entry.timestamp <= 0) {
        return;
    }
    if (entry.bq < 0 && entry.pci < 0.0f) {
        return;
    }
    const bool exists = LittleFS.exists(HISTORY_CSV_PATH);
    File file = LittleFS.open(HISTORY_CSV_PATH, exists ? "a" : "w");
    if (!file) {
        appendLog("Unable to append to history CSV");
        return;
    }
    if (!exists) {
        file.print(HISTORY_CSV_HEADER);
    }
    file.print(historyCsvLine(entry));
    file.close();
    trimHistoryFile();
}

std::pair<std::string, std::string> formatDateTime(std::time_t ts) {
    if (ts <= 0) {
        return {"n/a", "--:--"};
    }
    std::time_t localTs = ts + TIMEZONE_OFFSET_SECONDS;
    std::tm tm{};
    gmtime_r(&localTs, &tm);
    char dateBuf[16];
    char timeBuf[16];
    std::snprintf(dateBuf, sizeof(dateBuf), "%04d-%02d-%02d",
                  tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday);
    std::snprintf(timeBuf, sizeof(timeBuf), "%02d:%02d", tm.tm_hour, tm.tm_min);
    return {dateBuf, timeBuf};
}

std::vector<HistoryRow>
buildHistoryRows(const std::vector<HistoryEntry>& history) {
    std::vector<HistoryRow> rows;
    std::unordered_map<std::int64_t, HistoryEntry> hourBuckets;
    for (const auto& entry : history) {
        if (entry.timestamp <= 0) {
            continue;
        }
        std::int64_t bucket = entry.timestamp / 3600;
        hourBuckets[bucket] = entry;
    }
    std::time_t now = std::time(nullptr);
    std::time_t currentHour = now - (now % 3600);
    for (std::size_t idx = 0; idx < MAX_HISTORY_ENTRIES; ++idx) {
        std::time_t targetTs = currentHour - static_cast<std::time_t>(idx) * 3600;
        std::int64_t bucket = targetTs / 3600;
        auto it = hourBuckets.find(bucket);
        if (it != hourBuckets.end()) {
            auto dt = formatDateTime(targetTs);
            const HistoryEntry& entry = it->second;
            float pciValue = entry.pci < 0 ? 0.0f : entry.pci;
            int bqValue = entry.bq < 0 ? 0 : entry.bq;
            char pciBuf[16];
            char bqBuf[16];
            std::snprintf(pciBuf, sizeof(pciBuf), "%.2f", pciValue);
            std::snprintf(bqBuf, sizeof(bqBuf), "%d", bqValue);
            HistoryRow row;
            row.date = dt.first;
            row.time = dt.second;
            row.pci = pciBuf;
            row.bq = bqBuf;
            row.placeholder = false;
            row.high = pciValue > 4.0f;
            rows.push_back(row);
        } else {
            auto dt = formatDateTime(targetTs);
            HistoryRow row;
            row.date = dt.first;
            row.time = dt.second;
            row.pci = "0.00";
            row.bq = "0";
            row.placeholder = true;
            row.high = false;
            rows.push_back(row);
        }
    }
    return rows;
}

std::string escapeHtml(const std::string& value) {
    std::string result;
    result.reserve(value.size());
    for (char c : value) {
        switch (c) {
            case '&': result += "&amp;"; break;
            case '<': result += "&lt;"; break;
            case '>': result += "&gt;"; break;
            case '"': result += "&quot;"; break;
            case '\'': result += "&#39;"; break;
            default: result.push_back(c); break;
        }
    }
    return result;
}

AppState snapshotState() {
    AppState copy;
    if (gStateMutex && xSemaphoreTakeRecursive(gStateMutex, portMAX_DELAY) == pdTRUE) {
        copy = gState;
        xSemaphoreGiveRecursive(gStateMutex);
    }
    return copy;
}

std::vector<LogEntry> snapshotLogs() {
    std::vector<LogEntry> logs;
    if (gLogMutex && xSemaphoreTakeRecursive(gLogMutex, portMAX_DELAY) == pdTRUE) {
        logs.assign(gLogBuffer.begin(), gLogBuffer.end());
        xSemaphoreGiveRecursive(gLogMutex);
    }
    return logs;
}

bool isShutdownRequested() {
    bool value = false;
    if (gStateMutex && xSemaphoreTakeRecursive(gStateMutex, portMAX_DELAY) == pdTRUE) {
        value = gState.shutdownRequested;
        xSemaphoreGiveRecursive(gStateMutex);
    }
    return value;
}

std::string renderIndexHtml() {
    const AppState state = snapshotState();
    std::ostringstream html;

    std::string currentLine = "Current: n/a";
    auto dt = formatDateTime(state.current.timestamp);
    if (state.current.valid) {
        std::string bqStr = state.current.nowBq >= 0 ? std::to_string(state.current.nowBq) : "n/a";
        char pciBuf[16];
        if (state.current.nowPci >= 0.0f) {
            std::snprintf(pciBuf, sizeof(pciBuf), "%.2f", state.current.nowPci);
        } else {
            std::snprintf(pciBuf, sizeof(pciBuf), "n/a");
        }
        currentLine = "Current: " + bqStr + " Bq/m3 (" + pciBuf + " pCi/L)";
    }

    auto rows = buildHistoryRows(state.history);
    std::ostringstream tableRows;
    for (const auto& row : rows) {
        std::string rowClass;
        if (row.placeholder) {
            rowClass = "placeholder";
        }
        if (row.high) {
            if (!rowClass.empty()) {
                rowClass += " ";
            }
            rowClass += "warning";
        }
        tableRows << "            <tr";
        if (!rowClass.empty()) {
            tableRows << " class=\"" << rowClass << "\"";
        }
        tableRows << "><td>" << escapeHtml(row.date) << "</td>"
                  << "<td>" << escapeHtml(row.time) << "</td>"
                  << "<td>" << escapeHtml(row.pci) << "</td>"
                  << "<td>" << escapeHtml(row.bq) << "</td></tr>\n";
    }

    char thresholdBuf[16];
    std::snprintf(thresholdBuf, sizeof(thresholdBuf), "%.2f", gFanThreshold);
    char hysteresisBuf[16];
    std::snprintf(hysteresisBuf, sizeof(hysteresisBuf), "%.2f", FAN_HYSTERESIS);
    std::string fanStatusText = gRelayState ? "On" : "Off";
    std::string fanStatusClass = std::string("fan-status ") + (gRelayState ? "on" : "off");
    std::string relayPinStr = std::to_string(gFanRelayPin);
    std::string availablePinsText = availableRelayPinsCsv();
    std::string deviceInfoText = chipDescriptor();

    html << "<!doctype html>\n"
         << "<html>\n"
         << "  <head>\n"
         << "    <meta charset=\"utf-8\">\n"
         << "    <meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">\n"
         << "    <title>Radon Monitor</title>\n"
         << "    <style>\n"
         << "      body { font-family: sans-serif; margin: 1rem; background: #f5f5f7; }\n"
         << "      .container { max-width: 560px; margin: 0 auto; background: #ffffff; border-radius: 12px; padding: 16px; box-shadow: 0 4px 10px rgba(0,0,0,0.08); }\n"
         << "      .current { font-size: 1.25rem; margin-bottom: 0.25rem; }\n"
         << "      .updated { color: #666; font-size: 0.9rem; margin-bottom: 0.75rem; }\n"
         << "      .csv-box { border: 1px solid #ddd; border-radius: 10px; padding: 10px; background: #fafafa; }\n"
         << "      .csv-box.expanded .table-wrap { max-height: none; }\n"
         << "      .toggle { margin-bottom: 8px; padding: 6px 12px; font-size: 0.85rem; border: 1px solid #bbb; border-radius: 6px; background: #f1f1f1; cursor: pointer; }\n"
         << "      .links { margin-top: 0.75rem; font-size: 0.85rem; }\n"
         << "      .links a { color: #0a84ff; text-decoration: none; }\n"
         << "      .links a:hover { text-decoration: underline; }\n"
         << "      .table-wrap { max-height: 320px; overflow-y: auto; border: 1px solid #d5d5d5; border-radius: 6px; }\n"
         << "      table { width: 100%; border-collapse: collapse; font-family: monospace; font-size: 0.82rem; }\n"
         << "      th, td { border: 1px solid #cfd2d9; padding: 4px 6px; text-align: left; }\n"
         << "      thead th { background: #eef1f4; }\n"
         << "      tr.placeholder td { color: #999; }\n"
         << "      tr.warning td { background: #ffe6e6; color: #a00020; }\n"
         << "      .fan-box { margin-top: 1rem; border: 1px solid #e0d4c2; border-radius: 10px; padding: 14px; background: #fff8f1; }\n"
         << "      .fan-box h2 { margin: 0 0 0.5rem 0; font-size: 1.1rem; }\n"
         << "      .fan-meta { margin: 0.35rem 0; font-size: 0.95rem; }\n"
         << "      .fan-status { font-weight: 600; }\n"
         << "      .fan-status.on { color: #0a8f08; }\n"
         << "      .fan-status.off { color: #b00020; }\n"
         << "      .fan-form label { display: block; margin-top: 0.75rem; font-size: 0.9rem; }\n"
         << "      .fan-form input { width: 100%; padding: 8px; border: 1px solid #cfd7e6; border-radius: 6px; font-size: 0.95rem; }\n"
         << "      .fan-form button { margin-top: 10px; width: 100%; padding: 10px; border: none; border-radius: 6px; background: #0a84ff; color: #fff; font-size: 1rem; cursor: pointer; }\n"
         << "      .fan-form button:hover { background: #0063ce; }\n"
         << "      .note { margin-top: 0.6rem; font-size: 0.85rem; color: #666; }\n"
         << "      .table-wrap::-webkit-scrollbar { width: 8px; }\n"
         << "      .table-wrap::-webkit-scrollbar-thumb { background: #c1c1c1; border-radius: 4px; }\n"
         << "    </style>\n"
         << "  </head>\n"
         << "  <body>\n"
         << "    <div class=\"container\">\n"
         << "      <div class=\"current\">" << escapeHtml(currentLine) << "</div>\n"
         << "      <div class=\"updated\">Updated: " << escapeHtml(dt.first) << " " << escapeHtml(dt.second) << "</div>\n"
         << "      <div class=\"fan-box\">\n"
         << "        <h2>Fan Control</h2>\n"
         << "        <div class=\"fan-meta\">Fan Threshold: <span id=\"fan-threshold-value\">" << escapeHtml(std::string(thresholdBuf)) << "</span> pCi/L</div>\n"
         << "        <div class=\"" << fanStatusClass << "\" id=\"fan-status-text\">Fan Status: " << escapeHtml(fanStatusText) << "</div>\n"
         << "        <div class=\"fan-meta\">Relay Pin: <span id=\"fan-pin-value\">" << escapeHtml(relayPinStr) << "</span></div>\n"
         << "        <form class=\"fan-form\" id=\"fan-form\">\n"
         << "          <label for=\"fan-threshold-input\">Set Threshold (pCi/L)</label>\n"
         << "          <input id=\"fan-threshold-input\" name=\"threshold\" type=\"number\" step=\"0.1\" min=\"0\" value=\"" << escapeHtml(std::string(thresholdBuf)) << "\">\n"
         << "          <label for=\"fan-pin-input\">Relay Pin (GPIO)</label>\n"
         << "          <input id=\"fan-pin-input\" name=\"pin\" type=\"number\" min=\"0\" value=\"" << escapeHtml(relayPinStr) << "\">\n"
         << "          <button type=\"submit\">Update Settings</button>\n"
         << "        </form>\n"
         << "        <div class=\"note\">Hysteresis: +/-" << escapeHtml(std::string(hysteresisBuf)) << " pCi/L<br>"
         << "Available pins: <span id=\"fan-pins-list\">" << escapeHtml(availablePinsText) << "</span><br>"
         << "Device: <span id=\"fan-chip-info\">" << escapeHtml(deviceInfoText) << "</span></div>\n"
         << "      </div>\n"
         << "      <div class=\"csv-box\" id=\"history-box\">\n"
         << "        <div class=\"links\"><a href=\"/history.csv\" download>Download full history (CSV)</a></div>\n"
         << "        <button class=\"toggle\" id=\"history-toggle\">Expand</button>\n"
         << "        <div class=\"table-wrap\">\n"
         << "          <table>\n"
         << "            <thead><tr><th>Date</th><th>Time</th><th>pCi/L</th><th>Bq/m3</th></tr></thead>\n"
         << "            <tbody>\n"
         << tableRows.str()
         << "            </tbody>\n"
         << "          </table>\n"
         << "        </div>\n"
         << "      </div>\n"
         << "    </div>\n"
         << "    <script>\n"
         << "      (function() {\n"
         << "        var box = document.getElementById('history-box');\n"
         << "        var btn = document.getElementById('history-toggle');\n"
         << "        btn.addEventListener('click', function() {\n"
         << "          var expanded = box.classList.toggle('expanded');\n"
         << "          btn.textContent = expanded ? 'Collapse' : 'Expand';\n"
         << "        });\n"
         << "        var form = document.getElementById('fan-form');\n"
         << "        var thresholdInput = document.getElementById('fan-threshold-input');\n"
         << "        var thresholdValue = document.getElementById('fan-threshold-value');\n"
         << "        var statusText = document.getElementById('fan-status-text');\n"
         << "        var pinInput = document.getElementById('fan-pin-input');\n"
         << "        var pinValue = document.getElementById('fan-pin-value');\n"
         << "        var pinsList = document.getElementById('fan-pins-list');\n"
         << "        var chipInfo = document.getElementById('fan-chip-info');\n"
         << "        function applyFanData(data) {\n"
         << "          if (!data || typeof data !== 'object') {\n"
         << "            return;\n"
         << "          }\n"
         << "          if (!isNaN(data.threshold)) {\n"
         << "            var updated = Number(data.threshold).toFixed(2);\n"
         << "            thresholdValue.textContent = updated;\n"
         << "            thresholdInput.value = updated;\n"
         << "          }\n"
         << "          if (typeof data.relay_pin === 'number') {\n"
         << "            var pinText = String(data.relay_pin);\n"
         << "            pinValue.textContent = pinText;\n"
         << "            pinInput.value = pinText;\n"
         << "          }\n"
         << "          if (Array.isArray(data.available_pins)) {\n"
         << "            pinsList.textContent = data.available_pins.join(', ');\n"
         << "          }\n"
         << "          var on = !!data.relay_on;\n"
         << "          statusText.textContent = 'Fan Status: ' + (on ? 'On' : 'Off');\n"
         << "          statusText.className = 'fan-status ' + (on ? 'on' : 'off');\n"
         << "          if (data.device) {\n"
         << "            chipInfo.textContent = data.device;\n"
         << "          } else if (data.chip_model) {\n"
         << "            var deviceText = data.chip_model;\n"
         << "            if (typeof data.chip_revision !== 'undefined') {\n"
         << "              deviceText += ' rev ' + data.chip_revision;\n"
         << "            }\n"
         << "            if (data.arduino_variant) {\n"
         << "              deviceText += ' / ' + data.arduino_variant;\n"
         << "            }\n"
         << "            chipInfo.textContent = deviceText;\n"
         << "          }\n"
         << "        }\n"
         << "        function refreshFan() {\n"
         << "          fetch('/api/fan_status').then(function(resp){ return resp.json(); }).then(function(data){\n"
         << "            applyFanData(data);\n"
         << "          }).catch(function(){});\n"
         << "        }\n"
         << "        form.addEventListener('submit', function(ev) {\n"
         << "          ev.preventDefault();\n"
         << "          var val = parseFloat(thresholdInput.value);\n"
         << "          if (isNaN(val) || val < 0) {\n"
         << "            alert('Enter a valid threshold (>= 0).');\n"
         << "            return;\n"
         << "          }\n"
         << "          var pinVal = pinInput.value.trim();\n"
         << "          fetch('/api/fan_threshold', {\n"
         << "            method: 'POST',\n"
         << "            headers: { 'Content-Type': 'application/x-www-form-urlencoded' },\n"
         << "            body: 'threshold=' + encodeURIComponent(val.toFixed(2)) + '&pin=' + encodeURIComponent(pinVal)\n"
         << "          }).then(function(resp){\n"
         << "            return resp.json().then(function(body){ return { ok: resp.ok, body: body }; }).catch(function(){ return { ok: resp.ok, body: {} }; });\n"
         << "          }).then(function(result){\n"
         << "            if (!result.ok || (result.body && result.body.error)) {\n"
         << "              var msg = (result.body && result.body.error) ? result.body.error : 'Failed to update settings';\n"
         << "              if (result.body && Array.isArray(result.body.available_pins)) {\n"
         << "                msg += '\\nAvailable: ' + result.body.available_pins.join(', ');\n"
         << "              }\n"
         << "              alert(msg);\n"
         << "              location.reload();\n"
         << "              return;\n"
         << "            }\n"
         << "            applyFanData(result.body);\n"
         << "            setTimeout(function(){ location.reload(); }, 150);\n"
         << "          }).catch(function(){\n"
         << "            alert('Failed to update settings');\n"
         << "            location.reload();\n"
         << "          });\n"
         << "        });\n"
         << "        refreshFan();\n"
         << "      })();\n"
         << "    </script>\n"
         << "  </body>\n"
         << "</html>\n";

    return html.str();
}

void updateStateWithReading(const RadonReading& reading, const char* sourceTag) {
    if (!reading.valid) {
        appendLog("record_reading skipped (invalid reading)");
        return;
    }
    HistoryEntry entry;
    entry.timestamp = reading.timestamp;
    entry.bq = reading.nowBq;
    entry.pci = reading.nowPci;
    if (xSemaphoreTakeRecursive(gStateMutex, portMAX_DELAY) == pdTRUE) {
        gState.current = reading;
        if (entry.bq >= 0 || entry.pci >= 0.0f) {
            gState.history.push_back(entry);
            if (gState.history.size() > MAX_HISTORY_ENTRIES) {
                gState.history.erase(
                    gState.history.begin(),
                    gState.history.begin() + (gState.history.size() - MAX_HISTORY_ENTRIES));
            }
        }
        xSemaphoreGiveRecursive(gStateMutex);
    }
    appendHistoryCsv(entry);
    if (reading.nowBq >= 0 && reading.nowPci >= 0.0f) {
        appendLogf("%s updated state ts=%lu now_bq=%d now_pci=%.2f",
                   sourceTag ? sourceTag : "update",
                   static_cast<unsigned long>(reading.timestamp),
                   reading.nowBq,
                   reading.nowPci);
    } else {
        appendLog(std::string(sourceTag ? sourceTag : "update") + " recorded reading without full values");
    }
    applyFanControl(reading.nowPci);
}

bool collectReading(RadonReading& reading, const char* context) {
    if (!gBleMutex) {
        appendLog("BLE mutex not initialized");
        return false;
    }
    appendLog(std::string(context ? context : "collect") + " acquiring BLE client");
    if (xSemaphoreTake(gBleMutex, pdMS_TO_TICKS(NOTIFY_TIMEOUT_MS * 2)) != pdTRUE) {
        appendLog("BLE client busy");
        return false;
    }
    bool success = gBleClient.fetchReading(
        reading,
        [](const std::string& message) {
            appendLog(message);
        });
    xSemaphoreGive(gBleMutex);
    if (!success) {
        appendLog("BLE read failed: " + gBleClient.lastError());
        return false;
    }
    appendLog("BLE reading collected successfully");
    return true;
}

void runPollCycle(const char* reason) {
    bool success = false;
    RadonReading reading;
    for (std::uint8_t attempt = 1; attempt <= MAX_ATTEMPTS_PER_INTERVAL; ++attempt) {
        if (gState.shutdownRequested) {
            return;
        }
        appendLogf("poller collecting reading (attempt %u/%u) [%s]",
                   attempt,
                   MAX_ATTEMPTS_PER_INTERVAL,
                   reason ? reason : "scheduled");
        if (collectReading(reading, "poller")) {
            updateStateWithReading(reading, "poller");
            success = true;
            break;
        }
        feedWatchdog();
        if (attempt < MAX_ATTEMPTS_PER_INTERVAL) {
            vTaskDelay(pdMS_TO_TICKS(RETRY_DELAY_SECONDS * 1000));
        }
    }
    if (!success) {
        appendLog("poller exhausted attempts without success");
    }
}

void pollerTask(void* param) {
    appendLog("poller task started");
    esp_task_wdt_add(nullptr);
    bool first = true;
    while (!isShutdownRequested()) {
        if (!first) {
            appendLogf("poller sleeping %u s (shutdown=%d)",
                       POLL_INTERVAL_SECONDS,
                       isShutdownRequested() ? 1 : 0);
        }
        bool immediate = first;
        std::uint32_t remaining = first ? 0 : POLL_INTERVAL_SECONDS;
        while (!immediate && remaining > 0 && !isShutdownRequested()) {
            std::uint32_t chunk = remaining > SLEEP_CHUNK_SECONDS ? SLEEP_CHUNK_SECONDS : remaining;
            const std::uint32_t notified = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(chunk * 1000));
            if (notified > 0) {
                appendLog("poller immediate trigger received");
                immediate = true;
                break;
            }
            if (remaining >= chunk) {
                remaining -= chunk;
            } else {
                remaining = 0;
            }
            feedWatchdog();
        }
        if (isShutdownRequested()) {
            break;
        }
        runPollCycle(immediate ? "immediate" : "scheduled");
        first = false;
    }
    appendLog("poller task stopping");
    esp_task_wdt_delete(nullptr);
    vTaskDelete(nullptr);
}

void handleRoot() {
    const std::string html = renderIndexHtml();
    gServer.send(200, "text/html", html.c_str());
}

void handleApiCurrent() {
    const AppState state = snapshotState();
    ArduinoJson::JsonDocument doc;
    JsonObject obj = doc.to<JsonObject>();
    obj["ts"] = static_cast<long>(state.current.timestamp);
    if (state.current.nowBq >= 0) {
        obj["now_bq"] = state.current.nowBq;
    } else {
        obj["now_bq"] = nullptr;
    }
    if (state.current.nowPci >= 0.0f) {
        obj["now_pci"] = state.current.nowPci;
    } else {
        obj["now_pci"] = nullptr;
    }
    obj["generation"] = state.current.generation.c_str();
    obj["valid"] = state.current.valid;
    obj["fan_threshold"] = gFanThreshold;
    obj["fan_hysteresis"] = FAN_HYSTERESIS;
    obj["fan_relay_on"] = gRelayState;
    obj["fan_relay_pin"] = gFanRelayPin;
    auto fanPins = doc["fan_available_pins"].to<ArduinoJson::JsonArray>();
    addAvailablePins(fanPins);
    std::string output;
    serializeJson(doc, output);
    gServer.send(200, "application/json", output.c_str());
}

void handleApiHistory() {
    const AppState state = snapshotState();
    ArduinoJson::JsonDocument doc;
    JsonArray arr = doc.to<JsonArray>();
    for (const auto& entry : state.history) {
        JsonObject item = arr.add<JsonObject>();
        item["ts"] = static_cast<long>(entry.timestamp);
        if (entry.bq >= 0) {
            item["bq"] = entry.bq;
        } else {
            item["bq"] = nullptr;
        }
        if (entry.pci >= 0.0f) {
            item["pci"] = entry.pci;
        } else {
            item["pci"] = nullptr;
        }
    }
    std::string output;
    serializeJson(doc, output);
    gServer.send(200, "application/json", output.c_str());
}

void handleApiLogs() {
    const auto logs = snapshotLogs();
    ArduinoJson::JsonDocument doc;
    JsonArray arr = doc.to<JsonArray>();
    for (const auto& entry : logs) {
        JsonObject item = arr.add<JsonObject>();
        item["ts"] = static_cast<long>(entry.ts);
        item["msg"] = entry.message.c_str();
    }
    std::string output;
    serializeJson(doc, output);
    gServer.send(200, "application/json", output.c_str());
}

void handleApiFanStatus() {
    ArduinoJson::JsonDocument doc;
    doc["threshold"] = gFanThreshold;
    doc["hysteresis"] = FAN_HYSTERESIS;
    doc["relay_on"] = gRelayState;
    doc["relay_pin"] = gFanRelayPin;
    doc["chip_model"] = ESP.getChipModel();
    doc["chip_revision"] = ESP.getChipRevision();
#ifdef ARDUINO_VARIANT
    doc["arduino_variant"] = ARDUINO_VARIANT;
#endif
    std::string deviceDesc = chipDescriptor();
    doc["device"] = deviceDesc.c_str();
    auto pins = doc["available_pins"].to<ArduinoJson::JsonArray>();
    addAvailablePins(pins);
    std::string output;
    serializeJson(doc, output);
    gServer.send(200, "application/json", output.c_str());
}

void handleApiFanThreshold() {
    String body = gServer.hasArg("plain") ? gServer.arg("plain") : "";
    ArduinoJson::JsonDocument bodyDoc;
    bool bodyParsed = false;
    if (body.length() > 0 && deserializeJson(bodyDoc, body) == DeserializationError::Ok) {
        bodyParsed = true;
    }

    String thresholdStr;
    if (gServer.hasArg("threshold")) {
        thresholdStr = gServer.arg("threshold");
    } else if (bodyParsed && bodyDoc["threshold"].is<const char*>()) {
        thresholdStr = bodyDoc["threshold"].as<String>();
    }

    String pinStr;
    if (gServer.hasArg("pin")) {
        pinStr = gServer.arg("pin");
    } else if (bodyParsed && bodyDoc["pin"].is<const char*>()) {
        pinStr = bodyDoc["pin"].as<String>();
    }

    bool hasThreshold = thresholdStr.length() > 0;
    bool hasPin = pinStr.length() > 0;
    if (!hasThreshold && !hasPin) {
        sendFanError(400, "Provide threshold and/or pin parameters.");
        return;
    }

    bool changed = false;

    if (hasThreshold) {
        String trimmed = thresholdStr;
        trimmed.trim();
        if (trimmed.length() == 0) {
            sendFanError(400, "Threshold cannot be empty.");
            return;
        }
        const char* cstr = trimmed.c_str();
        char* endPtr = nullptr;
        float parsed = std::strtof(cstr, &endPtr);
        if (endPtr == cstr || (endPtr && *endPtr != '\0')) {
            sendFanError(400, "Invalid threshold value. Use digits (e.g., 4.0).");
            return;
        }
        if (parsed < 0.0f) {
            parsed = 0.0f;
        }
        if (std::fabs(parsed - gFanThreshold) > 0.0001f) {
            gFanThreshold = parsed;
            changed = true;
            appendLogf("Fan threshold updated to %.2f", gFanThreshold);
        }
    }

    if (hasPin) {
        std::string errorMsg;
        int parsedPin = gFanRelayPin;
        if (!parseRelayPinString(pinStr, parsedPin, errorMsg)) {
            sendFanError(400, errorMsg);
            return;
        }
        if (parsedPin != gFanRelayPin) {
            std::string cfgError;
            if (!configureRelayPin(parsedPin, cfgError)) {
                sendFanError(400, cfgError);
                return;
            }
            changed = true;
        }
    }

    if (changed) {
        saveFanConfig();
    }

    AppState currentState = snapshotState();
    applyFanControl(currentState.current.nowPci);

    ArduinoJson::JsonDocument resp;
    resp["threshold"] = gFanThreshold;
    resp["hysteresis"] = FAN_HYSTERESIS;
    resp["relay_on"] = gRelayState;
    resp["relay_pin"] = gFanRelayPin;
    resp["chip_model"] = ESP.getChipModel();
    resp["chip_revision"] = ESP.getChipRevision();
#ifdef ARDUINO_VARIANT
    resp["arduino_variant"] = ARDUINO_VARIANT;
#endif
    std::string deviceDesc = chipDescriptor();
    resp["device"] = deviceDesc.c_str();
    auto pins = resp["available_pins"].to<ArduinoJson::JsonArray>();
    addAvailablePins(pins);
    std::string output;
    serializeJson(resp, output);
    gServer.send(200, "application/json", output.c_str());
}

void handleApiCurrentValue() {
    bool refreshed = false;
    RadonReading reading;
    if (collectReading(reading, "api current_value")) {
        updateStateWithReading(reading, "api");
        refreshed = true;
    }
    const AppState state = snapshotState();
    float value = 0.0f;
    if (state.current.valid) {
        if (state.current.nowPci >= 0.0f) {
            value = state.current.nowPci;
        } else if (state.current.nowBq >= 0) {
            value = state.current.nowBq / 37.0f;
        }
    }
    char buffer[16];
    std::snprintf(buffer, sizeof(buffer), "%.3f", value);
    if (refreshed) {
        appendLog("current_value request refreshed reading");
    }
    gServer.send(200, "text/plain", buffer);
}

void handleApiReset() {
    ArduinoJson::JsonDocument doc;
    doc["status"] = "resetting";
    std::string output;
    serializeJson(doc, output);
    gServer.send(200, "application/json", output.c_str());
    appendLog("reset requested via api");
    delay(100);
    ESP.restart();
}

void handleApiShutdown() {
    if (xSemaphoreTakeRecursive(gStateMutex, portMAX_DELAY) == pdTRUE) {
        gState.shutdownRequested = true;
        xSemaphoreGiveRecursive(gStateMutex);
    }
    ArduinoJson::JsonDocument doc;
    doc["status"] = "shutting down";
    std::string output;
    serializeJson(doc, output);
    gServer.send(200, "application/json", output.c_str());
    appendLog("shutdown requested via api");
}

void handleConfigRoot() {
    StoredCredential stored;
    String storedSsid;
    if (loadStoredCredential(stored)) {
        storedSsid = stored.ssid.c_str();
    }
    String page;
    page.reserve(1024);
    page += F("<!doctype html><html><head><meta charset='utf-8'>"
              "<meta name='viewport' content='width=device-width,initial-scale=1'>"
              "<title>Radon Wi-Fi Setup</title>"
              "<style>"
              "body{font-family:sans-serif;background:#f4f6fb;margin:0;padding:2rem;}"
              ".card{max-width:420px;margin:0 auto;background:#fff;border-radius:12px;"
              "box-shadow:0 8px 24px rgba(0,0,0,0.08);padding:24px;}"
              "h1{margin-top:0;font-size:1.5rem;text-align:center;}"
              "label{display:block;margin-top:12px;font-size:0.95rem;}"
              "input{width:100%;padding:10px;margin-top:6px;border:1px solid #cfd7e6;"
              "border-radius:6px;font-size:1rem;}"
              "button{margin-top:18px;width:100%;padding:12px;border:none;border-radius:6px;"
              "background:#0a84ff;color:#fff;font-size:1rem;cursor:pointer;}"
              "button:hover{background:#0063ce;}"
              ".note{margin-top:12px;font-size:0.85rem;color:#555;text-align:center;}"
              "</style></head><body><div class='card'>"
              "<h1>Configure Wi-Fi</h1>"
              "<form method='POST' action='/configure'>"
              "<label for='ssid'>Wi-Fi SSID</label>"
              "<input id='ssid' name='ssid' required value='");
    page += storedSsid;
    page += F("'>"
              "<label for='password'>Password</label>"
              "<input id='password' name='password' type='password' placeholder='Leave empty for open network'>"
              "<button type='submit'>Save &amp; Reboot</button>"
              "</form>"
              "<div class='note'>After saving, the device will reboot and connect using the provided details.</div>"
              "</div></body></html>");
    gServer.send(200, "text/html", page);
}

void handleConfigSubmit() {
    if (!gServer.hasArg("ssid")) {
        gServer.send(400, "text/plain", "Missing ssid");
        return;
    }
    String ssid = gServer.arg("ssid");
    String password = gServer.arg("password");
    ssid.trim();
    password.trim();
    if (ssid.isEmpty()) {
        gServer.send(400, "text/plain", "SSID required");
        return;
    }
    if (!saveStoredCredential(std::string(ssid.c_str()), std::string(password.c_str()))) {
        gServer.send(500, "text/plain", "Failed to store credentials");
        return;
    }
    gServer.send(200, "text/html", "<html><body><h2>Credentials saved.</h2><p>Device will reboot now.</p></body></html>");
    delay(500);
    ESP.restart();
}

void handleHistoryCsv() {
    if (!LittleFS.exists(HISTORY_CSV_PATH)) {
        gServer.send(200, "text/csv", HISTORY_CSV_HEADER);
        return;
    }
    File file = LittleFS.open(HISTORY_CSV_PATH, "r");
    if (!file) {
        gServer.send(500, "text/plain", "failed to open history.csv");
        return;
    }
    gServer.streamFile(file, "text/csv");
    file.close();
}

void configureMainRoutes() {
    gServer.on("/", handleRoot);
    gServer.on("/api/current", handleApiCurrent);
    gServer.on("/api/history", handleApiHistory);
    gServer.on("/api/logs", handleApiLogs);
    gServer.on("/api/current_value", handleApiCurrentValue);
    gServer.on("/api/fan_status", handleApiFanStatus);
    gServer.on("/api/fan_threshold", HTTP_POST, handleApiFanThreshold);
    gServer.on("/api/reset", handleApiReset);
    gServer.on("/api/shutdown", handleApiShutdown);
    gServer.on("/history.csv", handleHistoryCsv);
}

void configureConfigRoutes() {
    gServer.on("/", HTTP_GET, handleConfigRoot);
    gServer.on("/configure", HTTP_POST, handleConfigSubmit);
    gServer.onNotFound(handleConfigRoot);
}

void startConfigPortal() {
    gConfigMode = true;
    appendLog("Starting Wi-Fi configuration portal");
    WiFi.mode(WIFI_AP);
    if (!WiFi.softAP(WIFI_CONFIG_AP_SSID)) {
        appendLog("Failed to start config AP");
    }
    IPAddress ip = WiFi.softAPIP();
    const String apMac = WiFi.softAPmacAddress();
    Serial.printf("Config portal IP: %s\n", ip.toString().c_str());
    Serial.printf("Config portal MAC: %s\n", apMac.c_str());
    appendLogf("Config portal active ssid=%s ip=%s mac=%s", WIFI_CONFIG_AP_SSID, ip.toString().c_str(), apMac.c_str());
    configureConfigRoutes();
    gServer.begin();
}

bool waitForConnection(std::uint32_t timeoutMs) {
    std::uint32_t start = millis();
    while (WiFi.status() != WL_CONNECTED &&
           (millis() - start) < timeoutMs) {
        delay(200);
        feedWatchdog();
    }
    return WiFi.status() == WL_CONNECTED;
}

bool connectToWiFi() {
    WiFi.mode(WIFI_STA);
    WiFi.disconnect(true, true);
    WiFi.setSleep(true);
    esp_wifi_set_ps(WIFI_PS_MIN_MODEM);

    auto attempt = [&](const char* ssid, const char* password, const char* source) -> bool {
        if (ssid == nullptr || std::strlen(ssid) == 0) {
            return false;
        }
        appendLogf("Connecting to SSID %s (%s)", ssid, source);
        if (password && std::strlen(password) > 0) {
            WiFi.begin(ssid, password);
        } else {
            WiFi.begin(ssid);
        }
        if (!waitForConnection(WIFI_CONNECT_TIMEOUT_MS)) {
            appendLog("Connection timed out");
            return false;
        }
        appendLogf("Connected to SSID %s", ssid);
        return true;
    };

    bool connected = false;
    for (std::uint8_t attemptIdx = 1; attemptIdx <= WIFI_MAX_RETRIES && !connected; ++attemptIdx) {
        appendLogf("Wi-Fi attempt %u/%u (default credentials)", attemptIdx, WIFI_MAX_RETRIES);
        for (std::size_t idx = 0; idx < WIFI_CREDENTIAL_COUNT && !connected; ++idx) {
            const auto& cred = WIFI_CREDENTIALS[idx];
            if (attempt(cred.ssid, cred.password, "default")) {
                connected = true;
            }
        }
        if (!connected) {
            delay(WIFI_RETRY_DELAY_MS);
        }
    }

    if (!connected) {
        StoredCredential stored;
        if (loadStoredCredential(stored)) {
            appendLog("Trying stored Wi-Fi credential");
            connected = attempt(stored.ssid.c_str(), stored.password.c_str(), "stored");
        }
    }

    if (!connected) {
        appendLog("Wi-Fi STA connection failed");
        return false;
    }

    const uint64_t mac = ESP.getEfuseMac();
    char hostname[32];
    std::snprintf(hostname, sizeof(hostname), "%s-%06llX", HOSTNAME_PREFIX,
                  static_cast<unsigned long long>(mac & 0xFFFFFFULL));
    WiFi.setHostname(hostname);
    const String ipStr = WiFi.localIP().toString();
    const String macStr = WiFi.macAddress();
    appendLogf("Connected to Wi-Fi, IP=%s hostname=%s mac=%s", ipStr.c_str(), hostname, macStr.c_str());
    Serial.printf("Device IP: %s\n", ipStr.c_str());
    Serial.printf("Device MAC: %s\n", macStr.c_str());
    return true;
}

void syncTime() {
    configTime(0, 0, "pool.ntp.org", "time.google.com", "time.nist.gov");
    struct tm timeinfo;
    for (int i = 0; i < 10; ++i) {
        if (getLocalTime(&timeinfo, 5000)) {
            appendLog("Time synchronized via NTP");
            return;
        }
        delay(500);
    }
    appendLog("Time sync failed");
}

void setup() {
    Serial.begin(115200);
    delay(200);
    appendLog("Booting Radon monitor (Arduino)");

    gStateMutex = xSemaphoreCreateRecursiveMutex();
    gLogMutex = xSemaphoreCreateRecursiveMutex();
    gBleMutex = xSemaphoreCreateMutex();
    ensureFileSystem();
    loadHistoryFromFile();
    loadFanConfig();
    std::string relayError;
    if (!configureRelayPin(gFanRelayPin, relayError)) {
        appendLog(relayError);
        if (!configureRelayPin(FAN_RELAY_DEFAULT_PIN, relayError)) {
            appendLog("Failed to configure default relay pin");
        }
    }
    appendLogf("Fan relay initial state %s (GPIO %d)", gRelayState ? "ON" : "OFF", gFanRelayPin);

    NimBLEDevice::init("radon-monitor");
    NimBLEDevice::setPower(ESP_PWR_LVL_P9);

    if (!connectToWiFi()) {
        startConfigPortal();
        return;
    }

    syncTime();

    esp_task_wdt_init(WATCHDOG_TIMEOUT_SECONDS, true);
    esp_task_wdt_add(nullptr);
    gWatchdogEnabled = true;

    configureMainRoutes();
    gServer.begin();
    appendLog("HTTP server listening on :80");

    xTaskCreatePinnedToCore(pollerTask, "radonPoller", 8192, nullptr, 1, &gPollerTaskHandle, 1);
    if (gPollerTaskHandle == nullptr) {
        appendLog("Failed to create poller task");
    }
}

void loop() {
    gServer.handleClient();
    if (gConfigMode) {
        delay(20);
        return;
    }
    feedWatchdog();
    delay(10);
    if (isShutdownRequested()) {
        appendLog("Main loop received shutdown request");
        delay(100);
        WiFi.disconnect(true, true);
        ESP.restart();
    }
}













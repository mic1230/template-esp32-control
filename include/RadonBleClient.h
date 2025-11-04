#pragma once

#include <NimBLEDevice.h>
#include <array>
#include <functional>
#include <string>

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

#include "AppConfig.h"
#include "RadonTypes.h"

class RadonBleClient {
public:
    using LogFn = std::function<void(const std::string&)>;

    RadonBleClient();
    ~RadonBleClient();

    bool fetchReading(RadonReading& out, LogFn logCb, std::uint32_t notifyTimeoutMs = NOTIFY_TIMEOUT_MS);
    const std::string& lastError() const { return lastError_; }
    void storeTargetDevice(const NimBLEAdvertisedDevice& device);
    void clearTargetDevice();

private:
    struct NotificationPacket {
        std::size_t length = 0;
        std::array<std::uint8_t, 64> buffer{};
    };

    bool scanForDevice(LogFn& logCb);
    bool connectAndDiscover(LogFn& logCb);
    bool waitForNotification(NotificationPacket& packet, std::uint32_t timeoutMs);
    bool handlePacket(const NotificationPacket& packet, RadonReading& reading, LogFn& logCb, bool& finished);
    void clearError() { lastError_.clear(); }
    void setError(const std::string& err) { lastError_ = err; }

    static void notifyThunk(NimBLERemoteCharacteristic* chr, std::uint8_t* data, std::size_t length, bool isNotify);

    static RadonBleClient* activeInstance_;

    NimBLEAdvertisedDevice* targetDevice_ = nullptr;
    NimBLEClient* client_ = nullptr;
    NimBLERemoteService* service_ = nullptr;
    NimBLERemoteCharacteristic* writeChar_ = nullptr;
    NimBLERemoteCharacteristic* readChar_ = nullptr;
    std::string generation_ = "unknown";
    QueueHandle_t notificationQueue_ = nullptr;
    std::string lastError_;
};

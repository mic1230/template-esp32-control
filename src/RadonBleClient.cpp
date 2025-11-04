#include "RadonBleClient.h"

#include <algorithm>
#include <cstring>
#include <sstream>
#include <vector>

#include <ctime>
#include <Arduino.h>

#include <esp_task_wdt.h>

namespace {
constexpr std::uint8_t CMD_INFO = 0x40;
constexpr std::uint8_t CMD_LIVE = 0x50;
constexpr std::uint8_t CMD_UPTIME = 0x51;

const NimBLEUUID SVC_V1("00001523-1212-efde-1523-785feabcd123");
const NimBLEUUID WR_V1("00001524-1212-efde-1523-785feabcd123");
const NimBLEUUID RD_V1("00001525-1212-efde-1523-785feabcd123");

const NimBLEUUID SVC_V2("00001523-0000-1000-8000-00805f9b34fb");
const NimBLEUUID WR_V2("00001524-0000-1000-8000-00805f9b34fb");
const NimBLEUUID RD_V2("00001525-0000-1000-8000-00805f9b34fb");

const NimBLEUUID SVC_SHORT((std::uint16_t)0x1523);
const NimBLEUUID WR_SHORT((std::uint16_t)0x1524);
const NimBLEUUID RD_SHORT((std::uint16_t)0x1525);

std::uint16_t le_u16(const std::uint8_t* data, std::size_t offset) {
    return static_cast<std::uint16_t>(data[offset]) |
           static_cast<std::uint16_t>(data[offset + 1] << 8);
}

class ScanCallbacks : public NimBLEAdvertisedDeviceCallbacks {
public:
    explicit ScanCallbacks(RadonBleClient* client, RadonBleClient::LogFn& logFn)
        : client_(client), logFn_(logFn) {}

    void onResult(NimBLEAdvertisedDevice* advertisedDevice) override {
        if (!advertisedDevice) {
            return;
        }
        if (!advertisedDevice->haveName()) {
            return;
        }
        std::string name = advertisedDevice->getName();
        if (name.rfind("FR:", 0) == 0) {
            if (logFn_) {
                logFn_(std::string("BLE: found target ") + name);
            }
            client_->storeTargetDevice(*advertisedDevice);
            NimBLEDevice::getScan()->stop();
        }
    }

private:
    RadonBleClient* client_;
    RadonBleClient::LogFn logFn_;
};
}  // namespace

RadonBleClient* RadonBleClient::activeInstance_ = nullptr;

RadonBleClient::RadonBleClient() {
    notificationQueue_ = xQueueCreate(10, sizeof(NotificationPacket));
}

RadonBleClient::~RadonBleClient() {
    if (notificationQueue_) {
        vQueueDelete(notificationQueue_);
        notificationQueue_ = nullptr;
    }
    if (readChar_) {
        readChar_ = nullptr;
    }
    if (writeChar_) {
        writeChar_ = nullptr;
    }
    if (service_) {
        service_ = nullptr;
    }
    if (client_) {
        NimBLEDevice::deleteClient(client_);
        client_ = nullptr;
    }
    clearTargetDevice();
}

bool RadonBleClient::scanForDevice(LogFn& logCb) {
    if (notificationQueue_) {
        xQueueReset(notificationQueue_);
    }
    clearTargetDevice();
    NimBLEScan* scan = NimBLEDevice::getScan();
    if (!scan) {
        setError("BLE scan unavailable");
        return false;
    }
    ScanCallbacks callbacks(this, logCb);
    scan->setAdvertisedDeviceCallbacks(&callbacks, true);
    scan->setInterval(30);
    scan->setWindow(30);
    scan->setActiveScan(true);
    if (logCb) {
        logCb("BLE: scanning for FR: devices");
    }
    NimBLEScanResults results = scan->start(10, false);
    scan->setAdvertisedDeviceCallbacks(nullptr, false);
    if (!targetDevice_) {
        std::ostringstream oss;
        oss << "BLE: no FR: advertisement found (results=" << results.getCount() << ")";
        setError(oss.str());
        return false;
    }
    return true;
}

bool RadonBleClient::connectAndDiscover(LogFn& logCb) {
    if (!targetDevice_) {
        setError("BLE: no target device to connect");
        return false;
    }
    if (client_) {
        NimBLEDevice::deleteClient(client_);
        client_ = nullptr;
    }
    client_ = NimBLEDevice::createClient();
    if (!client_) {
        setError("BLE: failed to create client");
        return false;
    }
    client_->setClientCallbacks(nullptr, false);
    client_->setConnectTimeout(10);
    client_->setConnectionParams(12, 24, 0, 60);

    if (logCb) {
        logCb("BLE: connecting to radon detector");
    }
    if (!client_->connect(targetDevice_)) {
        setError("BLE: connection attempt failed");
        return false;
    }

    generation_ = "V2+";
    service_ = client_->getService(SVC_V2);
    if (!service_) {
        service_ = client_->getService(SVC_SHORT);
    }
    if (!service_) {
        service_ = client_->getService(SVC_V1);
        if (service_) {
            generation_ = "V1";
        }
    }
    if (!service_) {
        setError("BLE: expected service 0x1523 missing");
        return false;
    }

    std::vector<NimBLEUUID> writeCandidates;
    std::vector<NimBLEUUID> readCandidates;
    if (generation_ == "V1") {
        writeCandidates = {WR_V1, WR_SHORT};
        readCandidates = {RD_V1, RD_SHORT};
    } else {
        writeCandidates = {WR_SHORT, WR_V1, WR_V2};
        readCandidates = {RD_SHORT, RD_V1, RD_V2};
    }

    writeChar_ = nullptr;
    for (const auto& uuid : writeCandidates) {
        writeChar_ = service_->getCharacteristic(uuid);
        if (writeChar_) {
            break;
        }
    }
    readChar_ = nullptr;
    for (const auto& uuid : readCandidates) {
        readChar_ = service_->getCharacteristic(uuid);
        if (readChar_) {
            break;
        }
    }

    if (!writeChar_ || !readChar_) {
        setError("BLE: expected characteristics missing");
        return false;
    }

    if (!readChar_->canNotify()) {
        setError("BLE: read characteristic does not support notifications");
        return false;
    }

    return true;
}

void RadonBleClient::storeTargetDevice(const NimBLEAdvertisedDevice& device) {
    clearTargetDevice();
    targetDevice_ = new NimBLEAdvertisedDevice(device);
}

void RadonBleClient::clearTargetDevice() {
    if (targetDevice_) {
        delete targetDevice_;
        targetDevice_ = nullptr;
    }
}

bool RadonBleClient::waitForNotification(NotificationPacket& packet, std::uint32_t timeoutMs) {
    if (!notificationQueue_) {
        return false;
    }
    const TickType_t ticks = pdMS_TO_TICKS(timeoutMs);
    if (xQueueReceive(notificationQueue_, &packet, ticks) == pdTRUE) {
        return true;
    }
    return false;
}

bool RadonBleClient::handlePacket(const NotificationPacket& packet, RadonReading& reading, LogFn& logCb, bool& finished) {
    finished = false;
    if (packet.length == 0) {
        return false;
    }
    const std::uint8_t cmd = packet.buffer[0];
    if (generation_ == "V1") {
        if (cmd == CMD_LIVE && packet.length >= 14) {
            float nowPci;
            float dayPci;
            float monthPci;
            std::memcpy(&nowPci, packet.buffer.data() + 2, sizeof(float));
            std::memcpy(&dayPci, packet.buffer.data() + 6, sizeof(float));
            std::memcpy(&monthPci, packet.buffer.data() + 10, sizeof(float));
            reading.nowPci = nowPci;
            reading.dayPci = dayPci;
            reading.monthPci = monthPci;
            reading.nowBq = static_cast<int>(nowPci * 37.0f + 0.5f);
            reading.dayBq = static_cast<int>(dayPci * 37.0f + 0.5f);
            reading.monthBq = static_cast<int>(monthPci * 37.0f + 0.5f);
            reading.valid = true;
            finished = true;
            return true;
        }
    } else {
        if (cmd == CMD_LIVE && packet.length >= 12) {
            reading.nowBq = le_u16(packet.buffer.data(), 2);
            reading.dayBq = le_u16(packet.buffer.data(), 4);
            reading.monthBq = le_u16(packet.buffer.data(), 6);
            reading.nowPci = reading.nowBq / 37.0f;
            reading.dayPci = reading.dayBq / 37.0f;
            reading.monthPci = reading.monthBq / 37.0f;
            reading.valid = true;
            finished = true;
            return true;
        }
        if (cmd == CMD_INFO && packet.length >= 54) {
            reading.peakBq = le_u16(packet.buffer.data(), 51);
            if (reading.peakBq >= 0) {
                reading.peakPci = reading.peakBq / 37.0f;
            }
            return true;
        }
        if (cmd == CMD_UPTIME && packet.length >= 8) {
            reading.uptimeMinutes = static_cast<std::uint32_t>(
                packet.buffer[4] |
                (packet.buffer[5] << 8) |
                (packet.buffer[6] << 16) |
                (packet.buffer[7] << 24));
            return true;
        }
    }
    if (logCb) {
        std::ostringstream oss;
        oss << "BLE: unhandled packet cmd=0x" << std::hex << static_cast<int>(cmd)
            << " len=" << std::dec << packet.length;
        logCb(oss.str());
    }
    return true;
}

bool RadonBleClient::fetchReading(RadonReading& out, LogFn logCb, std::uint32_t notifyTimeoutMs) {
    clearError();
    if (!notificationQueue_) {
        setError("BLE: notification queue unavailable");
        return false;
    }
    if (!scanForDevice(logCb)) {
        return false;
    }
    if (!connectAndDiscover(logCb)) {
        if (client_) {
            if (client_->isConnected()) {
                client_->disconnect();
            }
            NimBLEDevice::deleteClient(client_);
            client_ = nullptr;
        }
        clearTargetDevice();
        return false;
    }

    if (notificationQueue_) {
        xQueueReset(notificationQueue_);
    }

    activeInstance_ = this;
    bool subscribed = false;
    if (readChar_) {
        subscribed = readChar_->subscribe(true, notifyThunk, true);
    }
    if (!subscribed) {
        setError("BLE: failed to subscribe to notifications");
        activeInstance_ = nullptr;
        if (client_) {
            if (client_->isConnected()) {
                client_->disconnect();
            }
            NimBLEDevice::deleteClient(client_);
            client_ = nullptr;
        }
        clearTargetDevice();
        return false;
    }

    RadonReading reading;
    reading.generation = generation_;

    auto writeCommand = [&](std::uint8_t command) -> bool {
        if (!writeChar_) {
            return false;
        }
        std::uint8_t value[1] = {command};
        return writeChar_->writeValue(value, sizeof(value), true);
    };

    if (generation_ != "V1") {
        writeCommand(CMD_INFO);
    }
    writeCommand(CMD_LIVE);

    const auto deadline = static_cast<std::uint32_t>(millis() + notifyTimeoutMs);
    bool done = false;
    while (!done && static_cast<std::int32_t>(deadline - millis()) > 0) {
        esp_task_wdt_reset();
        NotificationPacket packet;
        const std::uint32_t remaining = deadline > millis() ? (deadline - millis()) : 0;
        if (!waitForNotification(packet, remaining)) {
            continue;
        }
        bool finished = false;
        if (!handlePacket(packet, reading, logCb, finished)) {
            continue;
        }
        if (finished) {
            done = true;
        } else {
            writeCommand(CMD_LIVE);
        }
    }

    if (readChar_) {
        readChar_->unsubscribe();
    }
    if (client_) {
        client_->disconnect();
        NimBLEDevice::deleteClient(client_);
        client_ = nullptr;
    }
    clearTargetDevice();
    activeInstance_ = nullptr;

    if (!done || !reading.valid) {
        setError("BLE: timed out waiting for reading");
        return false;
    }

    reading.timestamp = std::time(nullptr);
    out = reading;
    return true;
}

void RadonBleClient::notifyThunk(NimBLERemoteCharacteristic*, std::uint8_t* data, std::size_t length, bool) {
    if (!activeInstance_ || !activeInstance_->notificationQueue_) {
        return;
    }
    NotificationPacket packet;
    packet.length = std::min(length, packet.buffer.size());
    if (packet.length > 0) {
        std::memcpy(packet.buffer.data(), data, packet.length);
    }
    xQueueSend(activeInstance_->notificationQueue_, &packet, 0);
}

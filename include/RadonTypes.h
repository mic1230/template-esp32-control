#pragma once

#include <cstdint>
#include <string>
#include <vector>
#include <ctime>

struct RadonReading {
    std::time_t timestamp = 0;
    int nowBq = -1;
    float nowPci = -1.0f;
    int dayBq = -1;
    float dayPci = -1.0f;
    int monthBq = -1;
    float monthPci = -1.0f;
    int peakBq = -1;
    float peakPci = -1.0f;
    std::uint32_t uptimeMinutes = 0;
    std::string generation;
    bool valid = false;
};

struct HistoryEntry {
    std::time_t timestamp = 0;
    int bq = -1;
    float pci = -1.0f;
};

struct AppState {
    RadonReading current;
    std::vector<HistoryEntry> history;
    bool shutdownRequested = false;
};

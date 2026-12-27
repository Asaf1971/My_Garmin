#pragma once

#include <cstdint>

namespace battery_status {

enum class Status { OK, IO_ERROR, WRONG_CHIP, NO_BATTERY, INVALID_PERCENT };

struct Reading {
    Status status = Status::IO_ERROR;
    int percent = 0;
    bool charger_connected = false;
    bool charger_known = false;
    bool charging = false;
};

inline Reading decode(uint8_t chip, uint8_t status1, uint8_t status2,
                      uint8_t percent) {
    Reading result;
    if (chip != 0x4a) {
        result.status = Status::WRONG_CHIP;
        return result;
    }
    result.charger_known = true;
    result.charger_connected = (status1 & 0x20) && !(status2 & 0x08);
    result.charging = (status2 >> 5) == 1;
    if (!(status1 & 0x08)) result.status = Status::NO_BATTERY;
    else if (percent > 100) result.status = Status::INVALID_PERCENT;
    else {
        result.status = Status::OK;
        result.percent = percent;
    }
    return result;
}

inline bool lowPower(bool was_low, const Reading& reading) {
    if (reading.status != Status::OK) return was_low;
    if (was_low) return !(reading.charger_connected && reading.percent >= 35);
    return !reading.charger_connected && reading.percent < 20;
}

inline const char* statusText(Status status) {
    switch (status) {
        case Status::OK: return "available";
        case Status::IO_ERROR: return "I2C read failed";
        case Status::WRONG_CHIP: return "unexpected PMIC ID";
        case Status::NO_BATTERY: return "battery not detected";
        case Status::INVALID_PERCENT: return "invalid fuel gauge percentage";
    }
    return "unknown";
}

}  // namespace battery_status

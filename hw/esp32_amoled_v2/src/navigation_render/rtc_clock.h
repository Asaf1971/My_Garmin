#pragma once

#include <cstdint>
#include <cstdio>
#include "utc_time.h"

namespace rtc_clock {

enum class Status { OK, IO_ERROR, STOPPED, OSCILLATOR_STOPPED, INVALID_DATA };

inline int decodeBcd(uint8_t value) {
    const unsigned tens = value >> 4;
    const unsigned units = value & 0x0f;
    return units <= 9 && tens <= 9 ? static_cast<int>(tens * 10 + units) : -1;
}

inline Status decode(const uint8_t (&registers)[7], char (&label)[6]) {
    std::snprintf(label, sizeof(label), "--:--");
    const uint8_t control = registers[0];
    if (control & 0x20) return Status::STOPPED;
    if (registers[4] & 0x80) return Status::OSCILLATOR_STOPPED;
    if ((registers[5] & 0x80) || (registers[6] & 0xc0)) return Status::INVALID_DATA;
    const int second = decodeBcd(registers[4]);
    const int minute = decodeBcd(registers[5]);
    const bool twelveHour = (control & 0x02) != 0;
    const int hour = decodeBcd(registers[6] & (twelveHour ? 0x1f : 0x3f));
    if (second < 0 || second > 59 || minute < 0 || minute > 59 ||
        hour < 0 || (twelveHour ? (hour < 1 || hour > 12) : hour > 23)) {
        return Status::INVALID_DATA;
    }
    const int hour24 = twelveHour ? hour % 12 + ((registers[6] & 0x20) ? 12 : 0) : hour;
    std::snprintf(label, sizeof(label), "%02d:%02d", hour24, minute);
    return Status::OK;
}

inline Status decodeEpoch(const uint8_t (&registers)[11], int utcOffsetMinutes,
                          double& utcEpoch) {
    uint8_t clock[7];
    for (int i = 0; i < 7; ++i) clock[i] = registers[i];
    char label[6];
    const Status status = decode(clock, label);
    if (status != Status::OK) return status;
    if ((registers[7] & 0xc0) || (registers[9] & 0xe0)) return Status::INVALID_DATA;
    const int day = decodeBcd(registers[7]);
    const int month = decodeBcd(registers[9]);
    const int year = decodeBcd(registers[10]);
    const bool twelveHour = (registers[0] & 0x02) != 0;
    const int rawHour = decodeBcd(registers[6] & (twelveHour ? 0x1f : 0x3f));
    const int hour = twelveHour ? rawHour % 12 + ((registers[6] & 0x20) ? 12 : 0) : rawHour;
    double localEpoch;
    if (year < 0 || !utc_time::epoch(2000 + year, month, day, hour,
            decodeBcd(registers[5]), decodeBcd(registers[4]), localEpoch))
        return Status::INVALID_DATA;
    utcEpoch = localEpoch - utcOffsetMinutes * 60.0;
    return utcEpoch >= 0 ? Status::OK : Status::INVALID_DATA;
}

inline const char* statusText(Status status) {
    switch (status) {
        case Status::OK: return "available";
        case Status::IO_ERROR: return "I2C read failed";
        case Status::STOPPED: return "clock stopped";
        case Status::OSCILLATOR_STOPPED: return "oscillator stopped; set the RTC";
        case Status::INVALID_DATA: return "invalid time registers";
    }
    return "unknown status";
}

}  // namespace rtc_clock

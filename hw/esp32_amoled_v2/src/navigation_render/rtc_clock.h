#pragma once

#include <cstdint>
#include <cstdio>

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

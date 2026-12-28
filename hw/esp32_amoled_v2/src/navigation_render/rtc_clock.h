#pragma once

#include <cstdint>
#include <cstdio>
#include <cmath>
#include "utc_time.h"

namespace rtc_clock {

enum class Status { OK, IO_ERROR, STOPPED, OSCILLATOR_STOPPED, INVALID_DATA };

constexpr double kMinGpsEpoch = 1577836800.0;
constexpr double kMaxGpsEpoch = 4102444800.0;
constexpr uint32_t kSyncIntervalMs = 300000;
constexpr uint32_t kRetryIntervalMs = 30000;
constexpr uint32_t kFixFreshMs = 3000;

class SyncGuard {
public:
    void noFix() { have_fix_ = false; }
    void fix(double secondsOfDay, uint32_t now) {
        have_fix_ = std::isfinite(secondsOfDay) && secondsOfDay >= 0 && secondsOfDay < 86400;
        if (have_fix_) {
            fix_seconds_ = secondsOfDay;
            fix_ms_ = now;
        }
    }
    bool zdaMatchesFix(double epoch, uint32_t now) const {
        if (!have_fix_ || now - fix_ms_ > kFixFreshMs || !std::isfinite(epoch) || epoch < 0)
            return false;
        const double elapsed = (now - fix_ms_) / 1000.0;
        double delta = std::fmod(epoch, 86400.0) - fix_seconds_ - elapsed;
        if (delta > 43200) delta -= 86400;
        if (delta < -43200) delta += 86400;
        return std::fabs(delta) <= 1.5;
    }
    bool accept(double epoch) {
        if (!std::isfinite(epoch) || epoch < kMinGpsEpoch || epoch >= kMaxGpsEpoch ||
            (have_epoch_ && epoch < last_epoch_)) return false;
        last_epoch_ = epoch;
        have_epoch_ = true;
        return true;
    }
    bool due(uint32_t now) const {
        return !attempted_ || now - attempt_ms_ >= (succeeded_ ? kSyncIntervalMs : kRetryIntervalMs);
    }
    void attempted(uint32_t now) {
        attempt_ms_ = now;
        attempted_ = true;
        succeeded_ = false;
    }
    void succeeded() { succeeded_ = true; }
    void clockInvalid() { succeeded_ = false; }
private:
    bool have_fix_ = false;
    bool have_epoch_ = false;
    bool attempted_ = false;
    bool succeeded_ = false;
    double fix_seconds_ = 0;
    double last_epoch_ = 0;
    uint32_t fix_ms_ = 0;
    uint32_t attempt_ms_ = 0;
};

inline uint8_t encodeBcd(int value) {
    return static_cast<uint8_t>((value / 10) * 16 + value % 10);
}

// PCF85063 date registers are local time in 2000-2099, with weekday 0 = Sunday.
inline bool encodeEpoch(double utcEpoch, int offsetMinutes, bool twelveHour,
                        uint8_t (&registers)[7]) {
    if (!std::isfinite(utcEpoch) || utcEpoch < kMinGpsEpoch || utcEpoch >= kMaxGpsEpoch)
        return false;
    const double localEpoch = std::floor(utcEpoch) + static_cast<double>(offsetMinutes) * 60;
    if (localEpoch < 946684800.0 || localEpoch >= kMaxGpsEpoch) return false;
    int64_t seconds = static_cast<int64_t>(localEpoch);
    int days = static_cast<int>(seconds / 86400);
    const int weekday = (days + 4) % 7;
    int remaining = static_cast<int>(seconds % 86400);
    const int hour = remaining / 3600;
    remaining %= 3600;
    const int minute = remaining / 60;
    const int second = remaining % 60;
    int year = 1970;
    auto leap = [](int y) { return y % 4 == 0 && (y % 100 != 0 || y % 400 == 0); };
    while (days >= (leap(year) ? 366 : 365)) days -= leap(year++) ? 366 : 365;
    const int monthDays[] = {31, leap(year) ? 29 : 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    int month = 0;
    while (days >= monthDays[month]) days -= monthDays[month++];
    registers[0] = encodeBcd(second);
    registers[1] = encodeBcd(minute);
    registers[2] = twelveHour
        ? static_cast<uint8_t>(encodeBcd(hour % 12 == 0 ? 12 : hour % 12) | (hour >= 12 ? 0x20 : 0))
        : encodeBcd(hour);
    registers[3] = encodeBcd(days + 1);
    registers[4] = encodeBcd(weekday);
    registers[5] = encodeBcd(month + 1);
    registers[6] = encodeBcd(year - 2000);
    return true;
}

template <typename Write>
bool writeTime(uint8_t control, const uint8_t (&registers)[7], Write write) {
    const uint8_t stopped = control | 0x20;
    const uint8_t running = control & static_cast<uint8_t>(~0x20);
    if (!(control & 0x20) && !write(0x00, &stopped, 1)) return false;
    if (!write(0x04, registers, sizeof(registers))) return false;
    return write(0x00, &running, 1);
}

inline bool wouldRegress(double gpsEpoch, Status rtcStatus, double rtcEpoch) {
    return rtcStatus == Status::OK && std::floor(gpsEpoch) < rtcEpoch;
}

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

#pragma once

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cmath>
#include <cstring>

namespace diagnostic {

constexpr size_t kPreSamples = 18;
constexpr size_t kPostSamples = 10;
constexpr size_t kMaxCaptures = 3;
constexpr unsigned kSessionLimit = 12;
constexpr uint32_t kCooldownMs = 30000;
constexpr uint32_t kSampleMs = 250;
constexpr uint32_t kGpsStallMs = 3000;
constexpr uint32_t kUdpStallMs = 1500;
constexpr size_t kBacklogLimit = 4;
constexpr uint32_t kTouchGapMs = 100;
constexpr uint32_t kSlowTapMs = 600;
constexpr uint32_t kSlowPanMs = 250;
constexpr uint32_t kSlowLongPressMs = 1250;
constexpr uint32_t kHeldControlMs = 2000;
constexpr uint32_t kHeadingWindowMs = 1500;
constexpr double kHeadingMinSpeedKmh = 3.0;
constexpr double kRawJumpDeg = 90.0;
constexpr double kDisplayedJumpDeg = 60.0;
constexpr int kBatteryDropPct = 5;

inline bool headingJump(double delta, double speed, uint32_t elapsed, double threshold) {
    return elapsed <= kHeadingWindowMs && speed >= kHeadingMinSpeedKmh &&
        std::abs(std::remainder(delta, 360.0)) >= threshold;
}

class RawBearingMonitor {
public:
    bool update(bool valid, double bearing, double speed, uint32_t now) {
        if (!valid) return false;
        if (speed < kHeadingMinSpeedKmh) {
            have_previous_ = false;
            return false;
        }
        const bool jump = have_previous_ &&
            headingJump(bearing - previous_, speed, now - previous_ms_, kRawJumpDeg);
        previous_ = bearing;
        previous_ms_ = now;
        have_previous_ = true;
        return jump;
    }

private:
    double previous_ = 0.0;
    uint32_t previous_ms_ = 0;
    bool have_previous_ = false;
};

enum class Trigger : uint8_t {
    GPX_ERROR, GPS_STALL, UDP_STALL, UI_FREEZE, TOUCH_GESTURE_LATENCY,
    HEADING_JUMP, BATT_LOW, COUNT
};
enum class TriggerResult { ACCEPTED, COOLDOWN, LIMIT, BUSY, INVALID };

enum class UdpReason : uint8_t {
    NONE, OVERSIZE, INCOMPLETE, CHECKSUM_FORMAT, CHECKSUM_MISMATCH,
    INVALID_TIME, INVALID_DATE, INVALID_FIELDS, UNSUPPORTED, EMPTY, INVALID_FRAME,
    SEQUENCE_EXHAUSTED, OTHER
};

inline UdpReason udpReason(const char* error) {
    if (std::strcmp(error, "Invalid NMEA checksum") == 0) return UdpReason::CHECKSUM_FORMAT;
    if (std::strcmp(error, "NMEA checksum mismatch") == 0) return UdpReason::CHECKSUM_MISMATCH;
    if (std::strcmp(error, "Invalid NMEA time") == 0) return UdpReason::INVALID_TIME;
    if (std::strcmp(error, "Invalid RMC date") == 0) return UdpReason::INVALID_DATE;
    if (std::strcmp(error, "Unsupported or invalid NMEA sentence") == 0)
        return UdpReason::UNSUPPORTED;
    if (std::strcmp(error, "Empty NMEA datagram") == 0) return UdpReason::EMPTY;
    if (std::strcmp(error, "Invalid NMEA sentence") == 0) return UdpReason::INVALID_FRAME;
    if (std::strcmp(error, "NMEA datagram too large") == 0) return UdpReason::OVERSIZE;
    if (std::strncmp(error, "Invalid ", 8) == 0) return UdpReason::INVALID_FIELDS;
    return UdpReason::OTHER;
}

enum class TimestampSource : uint8_t { NONE, GPS, RTC };
enum class TimestampCheck : uint8_t { NONE, MISSING, NONFINITE, EPOCH_RANGE, NON_MONOTONIC };
enum class TimestampRecovery : uint8_t { NONE, PENDING, BUFFERED, SAVED, ENDED, SAVE_FAILED };

inline const char* timestampCheckName(TimestampCheck check) {
    switch (check) {
        case TimestampCheck::NONE: return "none";
        case TimestampCheck::MISSING: return "missing";
        case TimestampCheck::NONFINITE: return "nonfinite";
        case TimestampCheck::EPOCH_RANGE: return "out of range";
        case TimestampCheck::NON_MONOTONIC: return "non-monotonic";
    }
    return "unknown";
}

inline TimestampCheck timestampCheck(bool available, double epoch, bool hasPrevious,
                                     double previous) {
    if (!available) return TimestampCheck::MISSING;
    if (!std::isfinite(epoch)) return TimestampCheck::NONFINITE;
    if (epoch < 0 || epoch >= 4102444800.0) return TimestampCheck::EPOCH_RANGE;
    if (hasPrevious && std::floor(epoch * 1000.0) <= std::floor(previous * 1000.0))
        return TimestampCheck::NON_MONOTONIC;
    return TimestampCheck::NONE;
}

struct TimestampInfo {
    TimestampSource source = TimestampSource::NONE;
    TimestampCheck check = TimestampCheck::NONE;
    TimestampRecovery recovery = TimestampRecovery::NONE;
    int rtc_status = -1;
    uint32_t rejected_ms = 0, rejected_seq = 0, recovered_ms = 0, recovered_seq = 0;
    uint32_t rejection_count = 0;
    double gps_epoch = 0, selected_epoch = 0, previous_epoch = 0, delta_ms = 0;
    double ingress_seconds = 0;
    bool first_point = false, has_gps = false, has_selected = false, has_previous = false;
    bool has_rtc_raw = false, raw_truncated = false;
    char rmc_time_hex[41] = {}, rmc_date_hex[41] = {}, gga_time_hex[41] = {};
    char rtc_raw_hex[23] = {};
};

inline void hexField(char* output, size_t capacity, const char* data, size_t length,
                     bool& truncated) {
    static const char digits[] = "0123456789ABCDEF";
    const size_t count = (capacity - 1) / 2;
    if (length > count) truncated = true;
    if (length > count) length = count;
    for (size_t i = 0; i < length; ++i) {
        const auto value = static_cast<unsigned char>(data[i]);
        output[i * 2] = digits[value >> 4];
        output[i * 2 + 1] = digits[value & 15];
    }
    output[length * 2] = '\0';
}

inline void extractRawTimes(const char* data, size_t length, TimestampInfo& info) {
    size_t start = 0;
    while (start < length) {
        size_t end = start;
        while (end < length && data[end] != '\n' && data[end] != '\r') ++end;
        size_t first = start;
        while (first < end && (data[first] == ' ' || data[first] == '\t')) ++first;
        if (end - first >= 7 && data[first] == '$' && data[first + 6] == ',') {
            const bool rmc = std::memcmp(data + first + 3, "RMC", 3) == 0;
            const bool gga = std::memcmp(data + first + 3, "GGA", 3) == 0;
            if (rmc || gga) {
                size_t fieldStart = first + 7;
                for (unsigned field = 1; fieldStart <= end && field <= 9; ++field) {
                    size_t fieldEnd = fieldStart;
                    while (fieldEnd < end && data[fieldEnd] != ',' && data[fieldEnd] != '*')
                        ++fieldEnd;
                    if (field == 1) {
                        char* target = rmc ? info.rmc_time_hex : info.gga_time_hex;
                        hexField(target, sizeof(info.rmc_time_hex), data + fieldStart,
                                 fieldEnd - fieldStart, info.raw_truncated);
                    } else if (rmc && field == 9) {
                        hexField(info.rmc_date_hex, sizeof(info.rmc_date_hex), data + fieldStart,
                                 fieldEnd - fieldStart, info.raw_truncated);
                    }
                    if (fieldEnd == end || data[fieldEnd] == '*') break;
                    fieldStart = fieldEnd + 1;
                }
            }
        }
        start = end + 1;
    }
}

struct UdpRejection {
    UdpReason reason = UdpReason::NONE;
    int length = 0, received = 0;
    uint32_t ms = 0, local_seq_candidate = 0;
    char header[6] = {};
};

inline const char* name(Trigger trigger) {
    switch (trigger) {
        case Trigger::GPX_ERROR: return "GPX_ERROR";
        case Trigger::GPS_STALL: return "GPS_STALL";
        case Trigger::UDP_STALL: return "UDP_STALL";
        case Trigger::UI_FREEZE: return "UI_FREEZE";
        case Trigger::TOUCH_GESTURE_LATENCY: return "TOUCH_GESTURE_LATENCY";
        case Trigger::HEADING_JUMP: return "HEADING_JUMP";
        case Trigger::BATT_LOW: return "BATT_LOW";
        default: return "UNKNOWN";
    }
}

struct Sample {
    uint32_t ms = 0, gps_age_ms = 0, udp_age_ms = 0, gps_seq = 0;
    uint32_t rejected = 0, backlog = 0, render_ms = 0, touch_gap_ms = 0;
    uint32_t gesture_ms = 0;
    double lat = 0, lon = 0, raw_bearing_deg = 0, heading_deg = 0, speed_kmh = 0;
    double raw_heading_delta_deg = 0;
    int gps_status = 0, recording_state = 0, battery_status = 0, battery_pct = -1;
    int power_level = 0, charger = -1, charging = -1, map_orientation = 0, sd_write_status = -1;
    bool have_fix = false, recording_active = false, recording_error = false;
    bool sd_ready = false, sd_write_error = false;
    char nmea_type[6] = {};
    TimestampInfo timestamp;
    UdpRejection udp_rejection;
};

struct Capture {
    Sample records[kPreSamples + 1 + kPostSamples];
    size_t pre = 0, post = 0;
    Trigger trigger = Trigger::GPX_ERROR;
    const char* reason = "";
    bool used = false;
    bool ready() const { return used && post == kPostSamples; }
};

template <typename Writer>
bool writeAll(Writer& write, const char* data, size_t length) {
    while (length > 0) {
        const auto written = write(data, length);
        if (written <= 0 || static_cast<size_t>(written) > length) return false;
        data += written;
        length -= static_cast<size_t>(written);
    }
    return true;
}

template <typename Writer>
bool writeJsonLines(Writer write, const Capture& capture) {
    if (capture.pre > kPreSamples || capture.post > kPostSamples) return false;
    char buffer[1024];
    int length = std::snprintf(buffer, sizeof(buffer),
        "{\"trigger\":\"%s\",\"reason\":\"%s\",\"pre\":%u,\"post\":%u}\n",
        name(capture.trigger), capture.reason, static_cast<unsigned>(capture.pre),
        static_cast<unsigned>(capture.post));
    bool ok = length > 0 && static_cast<size_t>(length) < sizeof(buffer) &&
        writeAll(write, buffer, static_cast<size_t>(length));
    for (size_t i = 0; ok && i < capture.pre + 1 + capture.post; ++i) {
        const auto& s = capture.records[i];
        const char* phase = i < capture.pre ? "pre" : (i == capture.pre ? "trigger" : "post");
        length = std::snprintf(buffer, sizeof(buffer),
            "{\"phase\":\"%s\",\"ms\":%lu,\"gps_age_ms\":%lu,\"udp_age_ms\":%lu,"
            "\"gps_seq\":%lu,\"nmea\":\"%s\",\"fix\":%d,\"lat\":%.7f,\"lon\":%.7f,"
            "\"gps_status\":%d,\"rejected\":%lu,\"backlog\":%lu,"
            "\"recording_state\":%d,\"recording_active\":%d,\"recording_error\":%d,"
            "\"sd_ready\":%d,\"sd_write_error\":%d,\"sd_write_status\":%d,\"raw_bearing_deg\":%.2f,"
            "\"heading_deg\":%.2f,\"raw_heading_delta_deg\":%.2f,\"map_orientation\":%d,"
            "\"speed_kmh\":%.2f,\"render_ms\":%lu,"
            "\"maxTouchGapMs\":%lu,\"gesture_ms\":%lu,\"battery_status\":%d,"
            "\"battery_pct\":%d,\"charger\":%d,\"charging\":%d,\"power_level\":%d,",
            phase, static_cast<unsigned long>(s.ms), static_cast<unsigned long>(s.gps_age_ms),
            static_cast<unsigned long>(s.udp_age_ms), static_cast<unsigned long>(s.gps_seq),
            s.nmea_type, s.have_fix, s.lat, s.lon, s.gps_status,
            static_cast<unsigned long>(s.rejected), static_cast<unsigned long>(s.backlog),
            s.recording_state, s.recording_active, s.recording_error, s.sd_ready, s.sd_write_error,
            s.sd_write_status,
            s.raw_bearing_deg, s.heading_deg, s.raw_heading_delta_deg, s.map_orientation,
            s.speed_kmh, static_cast<unsigned long>(s.render_ms),
            static_cast<unsigned long>(s.touch_gap_ms), static_cast<unsigned long>(s.gesture_ms),
            s.battery_status, s.battery_pct, s.charger, s.charging, s.power_level);
        ok = length > 0 && static_cast<size_t>(length) < sizeof(buffer) &&
            writeAll(write, buffer, static_cast<size_t>(length));
        if (!ok) break;
        const auto& t = s.timestamp;
        const auto& u = s.udp_rejection;
        char gpsEpoch[48], selectedEpoch[48], previousEpoch[48], delta[48];
        auto number = [](char* out, size_t size, bool present, double value) {
            if (present && std::isfinite(value)) std::snprintf(out, size, "%.17g", value);
            else std::snprintf(out, size, "null");
        };
        number(gpsEpoch, sizeof(gpsEpoch), t.has_gps, t.gps_epoch);
        number(selectedEpoch, sizeof(selectedEpoch), t.has_selected, t.selected_epoch);
        number(previousEpoch, sizeof(previousEpoch), t.has_previous, t.previous_epoch);
        number(delta, sizeof(delta), t.has_previous && t.has_selected, t.delta_ms);
        length = std::snprintf(buffer, sizeof(buffer),
            "\"timestamp_source\":%u,\"timestamp_check\":%u,\"timestamp_recovery\":%u,"
            "\"timestamp_rejected_ms\":%lu,\"timestamp_rejected_seq\":%lu,"
            "\"timestamp_recovered_ms\":%lu,\"timestamp_recovered_seq\":%lu,"
            "\"timestamp_rejection_count\":%lu,"
            "\"timestamp_first_point\":%d,\"timestamp_rtc_status\":%d,"
            "\"timestamp_gps_epoch_s\":%s,\"timestamp_selected_epoch_s\":%s,"
            "\"timestamp_previous_epoch_s\":%s,\"timestamp_delta_ms\":%s,"
            "\"timestamp_ingress_s\":%.3f,\"timestamp_rmc_time_hex\":\"%s\","
            "\"timestamp_rmc_date_hex\":\"%s\",\"timestamp_gga_time_hex\":\"%s\","
            "\"timestamp_rtc_raw_hex\":\"%s\",\"timestamp_has_rtc_raw\":%d,\"timestamp_raw_truncated\":%d,"
            "\"udp_reject_reason\":%u,\"udp_reject_ms\":%lu,\"udp_reject_length\":%d,"
            "\"udp_reject_received\":%d,\"udp_reject_local_seq_candidate\":%lu,"
            "\"udp_reject_header\":\"%s\"}\n",
            static_cast<unsigned>(t.source), static_cast<unsigned>(t.check),
            static_cast<unsigned>(t.recovery), static_cast<unsigned long>(t.rejected_ms),
            static_cast<unsigned long>(t.rejected_seq), static_cast<unsigned long>(t.recovered_ms),
            static_cast<unsigned long>(t.recovered_seq), static_cast<unsigned long>(t.rejection_count),
            t.first_point, t.rtc_status,
            gpsEpoch, selectedEpoch, previousEpoch, delta, t.ingress_seconds,
            t.rmc_time_hex, t.rmc_date_hex, t.gga_time_hex, t.rtc_raw_hex,
            t.has_rtc_raw, t.raw_truncated,
            static_cast<unsigned>(u.reason), static_cast<unsigned long>(u.ms),
            u.length, u.received, static_cast<unsigned long>(u.local_seq_candidate), u.header);
        ok = length > 0 && static_cast<size_t>(length) < sizeof(buffer) &&
            writeAll(write, buffer, static_cast<size_t>(length));
    }
    return ok;
}

enum class WriteResult { OK, WRITE_FAILED, SYNC_FAILED, VERIFY_FAILED };

template <typename Writer, typename Sync, typename Size>
WriteResult writeSyncedCapture(Writer write, Sync sync, Size fileSize, const Capture& capture) {
    size_t total = 0;
    auto countingWrite = [&write, &total](const char* data, size_t length) {
        const auto result = write(data, length);
        if (result > 0 && static_cast<size_t>(result) <= length)
            total += static_cast<size_t>(result);
        return result;
    };
    if (!writeJsonLines(countingWrite, capture) || total == 0) return WriteResult::WRITE_FAILED;
    if (!sync()) return WriteResult::SYNC_FAILED;
    size_t actual = 0;
    if (!fileSize(actual) || actual == 0 || actual != total) return WriteResult::VERIFY_FAILED;
    return WriteResult::OK;
}

enum class AppendResult { OK, ORIGINAL_INVALID, WRITE_FAILED, SYNC_FAILED, VERIFY_FAILED, ROLLBACK_FAILED };

inline int formatRecoveryEvent(char* buffer, size_t capacity, uint32_t rejectedSeq,
                               TimestampRecovery state, uint32_t eventMs, uint32_t recoveredSeq) {
    return std::snprintf(buffer, capacity,
        "{\"type\":\"timestamp_recovery\",\"timestamp_rejected_seq\":%lu,"
        "\"timestamp_recovery\":%u,\"ms\":%lu,\"timestamp_recovered_seq\":%lu}\n",
        static_cast<unsigned long>(rejectedSeq), static_cast<unsigned>(state),
        static_cast<unsigned long>(eventMs), static_cast<unsigned long>(recoveredSeq));
}

template <typename Writer, typename Sync, typename Size, typename Rollback>
AppendResult appendSynced(Writer write, Sync sync, Size fileSize, Rollback rollback,
                          const char* data, size_t length) {
    size_t original = 0;
    if (length == 0 || !fileSize(original) || original == 0 || original > SIZE_MAX - length)
        return AppendResult::ORIGINAL_INVALID;
    AppendResult result = AppendResult::OK;
    if (!writeAll(write, data, length)) result = AppendResult::WRITE_FAILED;
    else if (!sync()) result = AppendResult::SYNC_FAILED;
    else {
        size_t actual = 0;
        if (!fileSize(actual) || actual != original + length) result = AppendResult::VERIFY_FAILED;
    }
    if (result != AppendResult::OK && (!rollback(original) || !sync()))
        return AppendResult::ROLLBACK_FAILED;
    return result;
}

class Ring {
public:
    void sample(const Sample& value) {
        for (auto& capture : captures_) {
            if (capture.used && capture.post < kPostSamples)
                capture.records[capture.pre + 1 + capture.post++] = value;
        }
        records_[next_] = value;
        next_ = (next_ + 1) % kPreSamples;
        if (count_ < kPreSamples) ++count_;
    }

    TriggerResult trigger(Trigger kind, const char* reason, const Sample& value) {
        const size_t index = static_cast<size_t>(kind);
        if (index >= static_cast<size_t>(Trigger::COUNT)) return TriggerResult::INVALID;
        if (completed_ >= kSessionLimit) return TriggerResult::LIMIT;
        if (seen_[index] && value.ms - last_[index] < kCooldownMs)
            return TriggerResult::COOLDOWN;
        for (auto& capture : captures_) {
            if (capture.used) continue;
            capture.used = true;
            capture.trigger = kind;
            capture.reason = reason;
            capture.pre = count_;
            capture.post = 0;
            const size_t first = (next_ + kPreSamples - count_) % kPreSamples;
            for (size_t i = 0; i < count_; ++i)
                capture.records[i] = records_[(first + i) % kPreSamples];
            capture.records[count_] = value;
            seen_[index] = true;
            last_[index] = value.ms;
            return TriggerResult::ACCEPTED;
        }
        return TriggerResult::BUSY;
    }

    Capture* ready() {
        for (auto& capture : captures_) if (capture.ready()) return &capture;
        return nullptr;
    }

    Capture* pending() {
        for (auto& capture : captures_) if (capture.used) return &capture;
        return nullptr;
    }

    bool complete(Capture& capture) {
        if (!capture.used || completed_ >= kSessionLimit) return false;
        capture.used = false;
        ++completed_;
        return true;
    }

    bool limitReached() const { return completed_ >= kSessionLimit; }

private:
    Sample records_[kPreSamples];
    Capture captures_[kMaxCaptures];
    size_t next_ = 0, count_ = 0;
    unsigned completed_ = 0;
    uint32_t last_[static_cast<size_t>(Trigger::COUNT)] = {};
    bool seen_[static_cast<size_t>(Trigger::COUNT)] = {};
};

}  // namespace diagnostic

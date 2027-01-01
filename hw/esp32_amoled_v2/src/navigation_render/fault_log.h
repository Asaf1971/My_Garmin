#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <new>

namespace fault_log {

constexpr size_t kTypes = 5;
constexpr size_t kThreshold = 21;
constexpr uint32_t kWindowMs = 60000;
constexpr uint32_t kEvaluationMs = 500;
constexpr size_t kEventCapacity = 4096;

enum class Type : uint8_t { UDP, NMEA, GPS, GPX, FREEZE };
enum class Reason : uint8_t {
    GAP, OVERSIZE, INCOMPLETE, BACKLOG, CHECKSUM, INVALID_RMC, NEGATIVE_SPEED,
    INVALID_NMEA, NO_FIX, IMU, NAV_FAIL, TIMESTAMP, SD_FAILURE, RECORDING_FAILURE,
    RENDER_SLOW, TICK_GAP
};

inline bool tickFreeze(bool recording, uint32_t elapsed_ms) {
    return recording && elapsed_ms >= 1000;
}

inline bool renderFreeze(bool recording, uint32_t elapsed_ms) {
    return recording && elapsed_ms >= 250;
}

struct Event {
    uint32_t ms, sequence, detail;
    Type type;
    uint8_t gps, rec;
    Reason reason;
};
static_assert(sizeof(Event) == 16, "Fault records must stay compact");

struct Snapshot {
    float speed = 0, heading = 0, altitude = 0, distance = 0;
    bool altitude_available = false;
    uint8_t gps = 0, rec = 0;
};

struct Context {
    uint32_t ms = 0, sequence = 0, detail = 0;
    Snapshot snapshot;
    Type type = Type::UDP;
    Reason reason = Reason::GAP;
};

inline const char* typeName(Type type) {
    switch (type) {
        case Type::UDP: return "UDP";
        case Type::NMEA: return "NMEA";
        case Type::GPS: return "GPS";
        case Type::GPX: return "GPX";
        case Type::FREEZE: return "FREEZE";
    }
    return "UNKNOWN";
}

inline const char* reasonName(Reason reason) {
    switch (reason) {
        case Reason::GAP: return "gap";
        case Reason::OVERSIZE: return "oversize";
        case Reason::INCOMPLETE: return "incomplete";
        case Reason::BACKLOG: return "backlog";
        case Reason::CHECKSUM: return "checksum";
        case Reason::INVALID_RMC: return "invalid_rmc";
        case Reason::NEGATIVE_SPEED: return "negative_speed";
        case Reason::INVALID_NMEA: return "invalid_nmea";
        case Reason::NO_FIX: return "no_fix";
        case Reason::IMU: return "imu";
        case Reason::NAV_FAIL: return "nav_fail";
        case Reason::TIMESTAMP: return "timestamp";
        case Reason::SD_FAILURE: return "sd_failure";
        case Reason::RECORDING_FAILURE: return "recording_failure";
        case Reason::RENDER_SLOW: return "render_slow";
        case Reason::TICK_GAP: return "tick_gap";
    }
    return "unknown";
}

class Log {
public:
    void start(Event* storage, size_t capacity, uint32_t now, uint64_t session_id) {
        storage_ = storage;
        capacity_ = capacity;
        session_id_ = session_id;
        count_ = context_count_ = 0;
        sequence_ = dropped_ = 0;
        last_evaluation_ = now;
        for (auto& state : states_) state = State{};
        active_ = storage != nullptr && capacity != 0;
    }

    bool active() const { return active_; }
    size_t count() const { return count_; }
    size_t contextCount() const { return context_count_; }
    uint32_t dropped() const { return dropped_; }
    uint64_t sessionId() const { return session_id_; }
    void close() { active_ = false; }

    void observe(Type type, Reason reason, uint32_t ms, uint8_t gps, uint8_t rec,
                 uint32_t detail = 0) {
        const size_t index = static_cast<size_t>(type);
        if (!active_ || index >= kTypes) return;
        State& state = states_[index];
        if (state.muted) return;
        const uint32_t sequence = sequence_++;
        if (count_ < capacity_)
            new (storage_ + count_++) Event{ms, sequence, detail, type, gps, rec, reason};
        else if (dropped_ != UINT32_MAX)
            ++dropped_;
        if (state.pending) return;
        size_t first = 0;
        while (first < state.count && ms - state.times[first] > kWindowMs) ++first;
        if (first) {
            std::memmove(state.times, state.times + first,
                         (state.count - first) * sizeof(state.times[0]));
            state.count -= first;
        }
        state.times[state.count++] = ms;
        if (state.count == kThreshold) {
            state.pending = true;
            state.reason = reason;
            state.detail = detail;
        }
    }

    void evaluate(uint32_t now, const Snapshot& snapshot, bool force = false) {
        if (!active_ || (!force && now - last_evaluation_ < kEvaluationMs)) return;
        last_evaluation_ = now;
        for (size_t i = 0; i < kTypes; ++i) {
            State& state = states_[i];
            if (!state.pending || state.muted) continue;
            Context& context = contexts_[context_count_++];
            context.ms = now;
            context.sequence = sequence_++;
            context.detail = state.detail;
            context.snapshot = snapshot;
            context.type = static_cast<Type>(i);
            context.reason = state.reason;
            state.pending = false;
            state.muted = true;
        }
    }

    template <typename Writer>
    bool writeCsv(Writer write) const {
        const char header[] = "kind,ms,type,gps,rec,reason,detail,speed_kmh,heading_deg,alt_m,dist_km\n";
        if (!writeAll(write, header, sizeof(header) - 1)) return false;
        size_t event = 0, context = 0;
        char line[256];
        while (event < count_ || context < context_count_) {
            int length;
            if (context == context_count_ ||
                (event < count_ && storage_[event].sequence < contexts_[context].sequence)) {
                const Event& e = storage_[event++];
                length = std::snprintf(line, sizeof(line), "E,%lu,%s,%u,%u,%s,%lu,,,,\n",
                    static_cast<unsigned long>(e.ms), typeName(e.type),
                    static_cast<unsigned>(e.gps), static_cast<unsigned>(e.rec),
                    reasonName(e.reason), static_cast<unsigned long>(e.detail));
            } else {
                const Context& c = contexts_[context++];
                char altitude[32] = {};
                if (c.snapshot.altitude_available)
                    std::snprintf(altitude, sizeof(altitude), "%.1f", c.snapshot.altitude);
                length = std::snprintf(line, sizeof(line), "C,%lu,%s,%u,%u,%s,%lu,%.1f,%.1f,%s,%.3f\n",
                    static_cast<unsigned long>(c.ms), typeName(c.type),
                    static_cast<unsigned>(c.snapshot.gps), static_cast<unsigned>(c.snapshot.rec),
                    reasonName(c.reason), static_cast<unsigned long>(c.detail),
                    c.snapshot.speed, c.snapshot.heading, altitude, c.snapshot.distance);
            }
            if (length <= 0 || static_cast<size_t>(length) >= sizeof(line) ||
                !writeAll(write, line, static_cast<size_t>(length))) return false;
        }
        if (dropped_) {
            const int length = std::snprintf(line, sizeof(line), "D,0,OVERFLOW,0,0,dropped,%lu,,,,\n",
                                             static_cast<unsigned long>(dropped_));
            if (length <= 0 || static_cast<size_t>(length) >= sizeof(line) ||
                !writeAll(write, line, static_cast<size_t>(length))) return false;
        }
        return true;
    }

private:
    struct State {
        uint32_t times[kThreshold] = {};
        size_t count = 0;
        uint32_t detail = 0;
        Reason reason = Reason::GAP;
        bool pending = false, muted = false;
    };

    template <typename Writer>
    static bool writeAll(Writer& write, const char* data, size_t size) {
        while (size) {
            const auto written = write(data, size);
            if (written <= 0 || static_cast<size_t>(written) > size) return false;
            data += written;
            size -= static_cast<size_t>(written);
        }
        return true;
    }

    Event* storage_ = nullptr;
    size_t capacity_ = 0, count_ = 0, context_count_ = 0;
    uint64_t session_id_ = 0;
    uint32_t sequence_ = 0, dropped_ = 0, last_evaluation_ = 0;
    bool active_ = false;
    State states_[kTypes];
    Context contexts_[kTypes];
};

enum class WriteResult { OK, WRITE_FAILED, SYNC_FAILED, VERIFY_FAILED };

template <typename Writer, typename Sync, typename Size>
WriteResult writeSynced(const Log& log, Writer write, Sync sync, Size fileSize) {
    size_t written = 0;
    auto countingWrite = [&write, &written](const char* data, size_t length) {
        const auto result = write(data, length);
        if (result > 0 && static_cast<size_t>(result) <= length)
            written += static_cast<size_t>(result);
        return result;
    };
    if (!log.writeCsv(countingWrite) || written == 0) return WriteResult::WRITE_FAILED;
    if (!sync()) return WriteResult::SYNC_FAILED;
    size_t actual = 0;
    if (!fileSize(actual) || actual != written) return WriteResult::VERIFY_FAILED;
    return WriteResult::OK;
}

} // namespace fault_log

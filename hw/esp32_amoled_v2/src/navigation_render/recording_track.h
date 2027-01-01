#pragma once

#include "../hybrid_amoled/geometry.h"
#include "nav_core.h"
#include "state_machine.h"

#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <limits>
#include <optional>

#ifdef _WIN32
#include <io.h>
#else
#include <unistd.h>
#endif

namespace nav_recording {

struct TrackPoint {
    double lat;
    double lon;
    double alt_m = std::numeric_limits<double>::quiet_NaN();
    double utc_epoch_sec = std::numeric_limits<double>::quiet_NaN();
};

inline bool acceptsFix(const core::NavigationStateMachine& state) {
    return state.state == core::SystemState::NAV_RECORDING &&
           state.nav_substate == core::NavSubState::RECORDING;
}

constexpr uint32_t kRmcDateMaxAgeMs = 5000;
constexpr double kRmcDateMaxSkewSec = 5.0;

// Which sentence supplied a point's UTC date: none (RTC), an RMC, or an earlier RMC (orphan GGA).
enum class DateOrigin { RTC, RMC, CACHED_RMC };

class RmcDateCache {
public:
    void remember(double epoch, uint32_t now) {
        epoch_ = epoch;
        ms_ = now;
        valid_ = std::isfinite(epoch);
    }
    std::optional<double> resolve(double secondsOfDay, uint32_t now) const {
        if (!valid_ || now - ms_ > kRmcDateMaxAgeMs) return std::nullopt;
        double delta = secondsOfDay - std::fmod(epoch_, 86400.0);
        if (delta < -43200) delta += 86400;  // midnight rollover
        if (delta > 43200) delta -= 86400;
        if (!(std::fabs(delta) <= kRmcDateMaxSkewSec)) return std::nullopt;
        return epoch_ + delta;
    }
private:
    double epoch_ = 0;
    uint32_t ms_ = 0;
    bool valid_ = false;
};

inline std::optional<double> resolveUtc(const core::GpsSample& fix, const RmcDateCache& cache,
                                        uint32_t now, DateOrigin& origin) {
    origin = DateOrigin::RTC;
    std::optional<double> utc = fix.utc_epoch_sec;
    if (utc) {
        origin = DateOrigin::RMC;
    } else if (fix.utc_seconds_of_day) {
        utc = cache.resolve(*fix.utc_seconds_of_day, now);
        if (utc) origin = DateOrigin::CACHED_RMC;
    }
    return utc;
}

class Track {
public:
    using Resize = void* (*)(void*, size_t);
    using Release = void (*)(void*);

    Track(Resize resize, Release release) : resize_(resize), release_(release) {}
    ~Track() { release_(points_); }
    Track(const Track&) = delete;
    Track& operator=(const Track&) = delete;

    bool reservePoint() {
        if (size_ < capacity_) return true;
        if (capacity_ > std::numeric_limits<size_t>::max() / 2 / sizeof(TrackPoint))
            return false;
        const size_t next = capacity_ ? capacity_ * 2 : 128;
        void* memory = resize_(points_, next * sizeof(TrackPoint));
        if (!memory) return false;
        points_ = static_cast<TrackPoint*>(memory);
        capacity_ = next;
        return true;
    }

    void appendReserved(const TrackPoint& point, DateOrigin origin = DateOrigin::RTC) {
        if (size_ != 0)
            distance_km_ += core::haversine_distance_m(
                points_[size_ - 1].lat, points_[size_ - 1].lon, point.lat, point.lon) / 1000.0;
        addAltitude(point.alt_m);
        points_[size_++] = point;
        last_origin_ = origin;
    }
    // Absorbs the other half of a split RMC/GGA fix; returns false for any other point.
    bool mergeCompanion(const TrackPoint& point, DateOrigin origin) {
        const bool pair =
            (last_origin_ == DateOrigin::RMC && origin == DateOrigin::CACHED_RMC) ||
            (last_origin_ == DateOrigin::CACHED_RMC && origin == DateOrigin::RMC);
        if (size_ == 0 || !pair ||
            std::llround(points_[size_ - 1].utc_epoch_sec * 1000.0) !=
                std::llround(point.utc_epoch_sec * 1000.0))
            return false;
        if (!std::isfinite(points_[size_ - 1].alt_m) && std::isfinite(point.alt_m)) {
            points_[size_ - 1].alt_m = point.alt_m;
            addAltitude(point.alt_m);
        }
        last_origin_ = DateOrigin::RTC;  // pair complete: further repeats are rejected
        return true;
    }
    void clear() {
        size_ = 0;
        distance_km_ = 0.0;
        elev_gain_m_ = 0.0;
        last_altitude_m_ = 0.0;
        has_altitude_ = false;
        last_origin_ = DateOrigin::RTC;
    }
    size_t size() const { return size_; }
    double distanceKm() const { return distance_km_; }
    double elevationGainM() const { return elev_gain_m_; }
    const TrackPoint& operator[](size_t index) const { return points_[index]; }

private:
    void addAltitude(double altitude) {
        if (!std::isfinite(altitude)) return;
        if (has_altitude_ && altitude > last_altitude_m_)
            elev_gain_m_ += altitude - last_altitude_m_;
        last_altitude_m_ = altitude;
        has_altitude_ = true;
    }

    DateOrigin last_origin_ = DateOrigin::RTC;
    Resize resize_;
    Release release_;
    TrackPoint* points_ = nullptr;
    size_t size_ = 0;
    size_t capacity_ = 0;
    double distance_km_ = 0.0;
    double elev_gain_m_ = 0.0;
    double last_altitude_m_ = 0.0;
    bool has_altitude_ = false;
};

inline hybrid_map::Point projectPoint(const TrackPoint& point, int zoom,
                                      const hybrid_map::Geometry& geometry) {
    const auto position = hybrid_map::project(point.lat, point.lon, zoom);
    const double dx = (position.x - geometry.tileX) * hybrid_map::kTileSize / geometry.scale;
    const double dy = (position.y - geometry.tileY) * hybrid_map::kTileSize / geometry.scale;
    return {hybrid_map::kWidth / 2.0 + geometry.cosine * dx + geometry.sine * dy,
            hybrid_map::kHeight / 2.0 - geometry.sine * dx + geometry.cosine * dy};
}

inline bool clipLine(hybrid_map::Point& a, hybrid_map::Point& b) {
    if (!std::isfinite(a.x) || !std::isfinite(a.y) ||
        !std::isfinite(b.x) || !std::isfinite(b.y)) return false;
    const double dx = b.x - a.x, dy = b.y - a.y;
    double first = 0.0, last = 1.0;
    const double p[] = {-dx, dx, -dy, dy};
    const double q[] = {a.x, hybrid_map::kWidth - 1.0 - a.x,
                        a.y, hybrid_map::kHeight - 1.0 - a.y};
    for (int i = 0; i < 4; ++i) {
        if (p[i] == 0.0) {
            if (q[i] < 0.0) return false;
            continue;
        }
        const double t = q[i] / p[i];
        if (p[i] < 0.0) first = std::max(first, t);
        else last = std::min(last, t);
        if (first > last) return false;
    }
    const auto start = a;
    a = {start.x + first * dx, start.y + first * dy};
    b = {start.x + last * dx, start.y + last * dy};
    return true;
}

inline void formatSessionId(uint64_t session_id, char (&output)[17]) {
    std::snprintf(output, sizeof(output), "%08lx%08lx",
                  static_cast<unsigned long>(session_id >> 32),
                  static_cast<unsigned long>(session_id & UINT32_MAX));
}

class GpxWriter {
public:
    using Sync = bool (*)(int);

    explicit GpxWriter(Sync sync) : sync_(sync) {}

    bool begin(int descriptor, uint64_t session_id) {
        error_ = nullptr;
        descriptor_ = descriptor;
        if (descriptor_ < 0) return fail("invalid GPX file descriptor");
        last_ms_ = -1;
        static const char header[] =
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
            "<gpx version=\"1.1\" creator=\"Garmin AMOLED\" "
            "xmlns=\"http://www.topografix.com/GPX/1/1\" "
            "xmlns:gpxtpx=\"http://www.garmin.com/xmlschemas/TrackPointExtension/v1\" "
            "xmlns:xsi=\"http://www.w3.org/2001/XMLSchema-instance\" "
            "xsi:schemaLocation=\"http://www.topografix.com/GPX/1/1 "
            "http://www.topografix.com/GPX/1/1/gpx.xsd\">\n"
            "  <metadata><name>Garmin AMOLED recording</name><desc>session_id=";
        char sessionId[17];
        formatSessionId(session_id, sessionId);
        return write(header) && write(sessionId) &&
            write("</desc></metadata>\n"
                  "  <trk><name>Garmin AMOLED recording</name><type>cycling</type><trkseg>\n");
    }

    bool append(const TrackPoint& point) {
        error_ = nullptr;
        if (!std::isfinite(point.lat) || point.lat < -90 || point.lat > 90 ||
            !std::isfinite(point.lon) || point.lon < -180 || point.lon > 180 ||
            !std::isfinite(point.utc_epoch_sec) || point.utc_epoch_sec < 0 ||
            point.utc_epoch_sec >= 4102444800.0 ||
            (!std::isnan(point.alt_m) && !std::isfinite(point.alt_m)))
            return fail("invalid GPX point");
        const auto milliseconds = static_cast<int64_t>(std::floor(point.utc_epoch_sec * 1000.0));
        if (milliseconds <= last_ms_) return fail("non-monotonic GPX timestamp");
        const std::time_t seconds = static_cast<std::time_t>(milliseconds / 1000);
        const std::tm* utc = std::gmtime(&seconds);
        if (!utc) return fail("cannot convert GPX timestamp");
        char time[40], elevation[64] = {};
        if (std::strftime(time, sizeof(time), "%Y-%m-%dT%H:%M:%S", utc) == 0)
            return fail("cannot format GPX timestamp");
        if (!std::isnan(point.alt_m)) {
            const int n = std::snprintf(elevation, sizeof(elevation), "<ele>%.1f</ele>", point.alt_m);
            if (n < 0 || static_cast<size_t>(n) >= sizeof(elevation))
                return fail("cannot format GPX elevation");
        }
        char line[240];
        const int length = std::snprintf(line, sizeof(line),
            "    <trkpt lat=\"%.7f\" lon=\"%.7f\">%s<time>%s.%03dZ</time></trkpt>\n",
            point.lat, point.lon, elevation, time, static_cast<int>(milliseconds % 1000));
        if (length < 0 || static_cast<size_t>(length) >= sizeof(line))
            return fail("cannot format GPX point");
        if (!write(line)) return false;
        last_ms_ = milliseconds;
        return true;
    }

    bool finish() {
        error_ = nullptr;
        if (descriptor_ < 0) return fail("invalid GPX file descriptor");
        bool synced = write("  </trkseg></trk>\n</gpx>\n");
        if (synced && !sync_(descriptor_)) synced = fail("GPX sync failed");
        const bool closed = close();
        return closed && synced;
    }

    bool close() {
        if (descriptor_ < 0) return true;
#ifdef _WIN32
        const bool ok = _close(descriptor_) == 0;
#else
        const bool ok = ::close(descriptor_) == 0;
#endif
        descriptor_ = -1;
        if (!ok && !error_) fail("GPX close failed");
        return ok;
    }

    const char* errorMessage() const { return error_ ? error_ : "unknown GPX error"; }

private:
    bool fail(const char* message) {
        error_ = message;
        return false;
    }

    bool write(const char* text) {
        size_t remaining = std::strlen(text);
        while (remaining) {
#ifdef _WIN32
            const auto written = _write(descriptor_, text, static_cast<unsigned int>(remaining));
#else
            const auto written = ::write(descriptor_, text, remaining);
#endif
            if (written <= 0) return fail("GPX write failed");
            text += written;
            remaining -= static_cast<size_t>(written);
        }
        return true;
    }

    Sync sync_;
    int descriptor_ = -1;
    int64_t last_ms_ = -1;
    const char* error_ = nullptr;
};

}  // namespace nav_recording

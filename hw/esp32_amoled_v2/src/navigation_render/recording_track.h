#pragma once

#include "../hybrid_amoled/geometry.h"
#include "state_machine.h"

#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <limits>

#ifdef _WIN32
#include <io.h>
#else
#include <unistd.h>
#endif

namespace nav_recording {

struct TrackPoint {
    double lat;
    double lon;
};

inline bool acceptsFix(const core::NavigationStateMachine& state) {
    return state.state == core::SystemState::NAV_RECORDING &&
           state.nav_substate == core::NavSubState::RECORDING;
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

    void appendReserved(const TrackPoint& point) { points_[size_++] = point; }
    void clear() { size_ = 0; }
    size_t size() const { return size_; }
    const TrackPoint& operator[](size_t index) const { return points_[index]; }

private:
    Resize resize_;
    Release release_;
    TrackPoint* points_ = nullptr;
    size_t size_ = 0;
    size_t capacity_ = 0;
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

class GpxWriter {
public:
    using Sync = bool (*)(int);

    explicit GpxWriter(Sync sync) : sync_(sync) {}

    bool begin(int descriptor) {
        descriptor_ = descriptor;
        if (descriptor_ < 0) return false;
        static const char header[] =
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
            "<gpx version=\"1.1\" creator=\"Garmin AMOLED\" "
            "xmlns=\"http://www.topografix.com/GPX/1/1\" "
            "xmlns:xsi=\"http://www.w3.org/2001/XMLSchema-instance\" "
            "xsi:schemaLocation=\"http://www.topografix.com/GPX/1/1 "
            "http://www.topografix.com/GPX/1/1/gpx.xsd\">\n"
            "  <metadata><name>Garmin AMOLED recording</name></metadata>\n"
            "  <trk><name>Garmin AMOLED recording</name><trkseg>\n";
        return write(header);
    }

    bool append(const TrackPoint& point) {
        char line[96];
        const int length = std::snprintf(line, sizeof(line),
            "    <trkpt lat=\"%.7f\" lon=\"%.7f\"></trkpt>\n", point.lat, point.lon);
        if (length < 0 || static_cast<size_t>(length) >= sizeof(line) ||
            !write(line)) return false;
        return true;
    }

    bool finish() {
        if (descriptor_ < 0) return false;
        const bool synced = write("  </trkseg></trk>\n</gpx>\n") && sync_(descriptor_);
        return close() && synced;
    }

    bool close() {
        if (descriptor_ < 0) return true;
#ifdef _WIN32
        const bool ok = _close(descriptor_) == 0;
#else
        const bool ok = ::close(descriptor_) == 0;
#endif
        descriptor_ = -1;
        return ok;
    }

private:
    bool write(const char* text) {
        size_t remaining = std::strlen(text);
        while (remaining) {
#ifdef _WIN32
            const auto written = _write(descriptor_, text, static_cast<unsigned int>(remaining));
#else
            const auto written = ::write(descriptor_, text, remaining);
#endif
            if (written <= 0) return false;
            text += written;
            remaining -= static_cast<size_t>(written);
        }
        return true;
    }

    Sync sync_;
    int descriptor_ = -1;
};

}  // namespace nav_recording

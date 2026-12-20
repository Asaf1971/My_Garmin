#pragma once

#include "comm_and_io.h"
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace hybrid_map {
constexpr int kWidth = 368;
constexpr int kHeight = 448;
constexpr int kTileSize = 256;
constexpr double kPi = 3.14159265358979323846;

struct Geometry {
    int centerX;
    int centerY;
    double tileX;
    double tileY;
    double scale;
    double cosine;
    double sine;
};

struct Point {
    double x;
    double y;
};

inline Point project(double latitude, double longitude, int zoom) {
    const double lat = std::max(-85.05112878, std::min(85.05112878, latitude));
    const double lon = std::max(-180.0, std::min(180.0, longitude));
    const int count = 1 << zoom;
    return {(lon + 180.0) / 360.0 * count,
            (1.0 - std::asinh(std::tan(lat * kPi / 180)) / kPi) / 2.0 * count};
}

struct TilePixel {
    int dx;
    int dy;
    int offset;
};

inline TilePixel tilePixel(float x, float y) {
    int ix = static_cast<int>(x);
    int iy = static_cast<int>(y);
    if (x < ix) --ix;
    if (y < iy) --iy;
    const int dx = ix >= 0 ? ix / kTileSize : -1 - (-1 - ix) / kTileSize;
    const int dy = iy >= 0 ? iy / kTileSize : -1 - (-1 - iy) / kTileSize;
    const int px = ix - dx * kTileSize;
    const int py = iy - dy * kTileSize;
    return {dx, dy, py * kTileSize + px};
}

struct TilePosition {
    int x;
    int y;
    bool valid;
};

inline TilePosition resolveTile(const core::TileKey& key, const core::TileKey& center,
                                int centerX, int centerY, int zoom) {
    const int64_t x = static_cast<int64_t>(centerX) + std::get<1>(key) - std::get<1>(center);
    const int64_t y = static_cast<int64_t>(centerY) - (std::get<2>(key) - std::get<2>(center));
    const int64_t count = int64_t{1} << zoom;
    if (x < 0 || y < 0 || x >= count || y >= count) return {-1, -1, false};
    return {static_cast<int>(x), static_cast<int>(y), true};
}

inline Geometry geometry(const core::RenderSnapshot& snapshot) {
    constexpr double widths[] = {24000, 12000, 5000, 2500, 600, 150};
    const double heading = snapshot.map_orientation == "HEAD_UP" ? snapshot.heading_deg * kPi / 180 : 0;
    const double cosine = std::cos(heading), sine = std::sin(heading);
    const double panX = snapshot.pan_active ? snapshot.pan_offset_px[0] : 0;
    const double panY = snapshot.pan_active ? snapshot.pan_offset_px[1] : 0;
    const double rotatedPanX = panX * cosine + panY * sine;
    const double rotatedPanY = -panX * sine + panY * cosine;
    const double ppm = kWidth / widths[snapshot.zoom - 11];
    const double latitude = snapshot.lat + rotatedPanY / ppm / 111320.0;
    const double lonFactor = 111320.0 * std::cos(snapshot.lat * kPi / 180);
    const double longitude = std::abs(lonFactor) > 1e-9 ?
        snapshot.lon - rotatedPanX / ppm / lonFactor : snapshot.lon;
    const double lat = std::max(-85.05112878, std::min(85.05112878, latitude));
    const int count = 1 << snapshot.zoom;
    const Point tile = project(latitude, longitude, snapshot.zoom);
    const double tileX = tile.x;
    const double tileY = tile.y;
    const int cx = static_cast<int>(std::max(0.0, std::min(double(count - 1), std::floor(tileX))));
    const int cy = static_cast<int>(std::max(0.0, std::min(double(count - 1), std::floor(tileY))));
    const double metersPerPixel = std::cos(lat * kPi / 180) * 40075016.68557849 / (count * kTileSize);
    return {cx, cy, tileX, tileY, 1.0 / (ppm * metersPerPixel), cosine, sine};
}

inline Point positionOnScreen(const core::RenderSnapshot& snapshot, const Geometry& g) {
    const Point position = project(snapshot.lat, snapshot.lon, snapshot.zoom);
    const double dx = (position.x - g.tileX) * kTileSize / g.scale;
    const double dy = (position.y - g.tileY) * kTileSize / g.scale;
    return {kWidth / 2.0 + g.cosine * dx + g.sine * dy,
            kHeight / 2.0 - g.sine * dx + g.cosine * dy};
}
} // namespace hybrid_map

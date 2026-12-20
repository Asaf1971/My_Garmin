#pragma once

#include "../hybrid_amoled/geometry.h"
#include "../hybrid_amoled/tile_cache.h"

#include <algorithm>
#include <vector>

namespace nav_render {

inline bool select_render_tiles(
    const core::RenderSnapshot& snapshot,
    const hybrid_map::Geometry& geometry,
    std::vector<hybrid_map::CacheKey>& selected,
    std::size_t capacity = 16) {
    selected.clear();
    selected.reserve(capacity);
    const float centerX = static_cast<float>(
        (geometry.tileX - geometry.centerX) * hybrid_map::kTileSize);
    const float centerY = static_cast<float>(
        (geometry.tileY - geometry.centerY) * hybrid_map::kTileSize);
    const float dxX = static_cast<float>(geometry.cosine * geometry.scale);
    const float dxY = static_cast<float>(geometry.sine * geometry.scale);
    const int tileCount = 1 << snapshot.zoom;

    for (int y = 0; y < hybrid_map::kHeight; ++y) {
        const float sy = static_cast<float>(y - hybrid_map::kHeight / 2);
        const float rowX = centerX - dxY * sy;
        const float rowY = centerY + dxX * sy;
        for (int x = 0; x < hybrid_map::kWidth; ++x) {
            const float sx = static_cast<float>(x - hybrid_map::kWidth / 2);
            const auto pixel = hybrid_map::tilePixel(rowX + dxX * sx, rowY + dxY * sx);
            const hybrid_map::CacheKey key{
                snapshot.zoom, geometry.centerX + pixel.dx, geometry.centerY + pixel.dy};
            if (key.x < 0 || key.y < 0 || key.x >= tileCount || key.y >= tileCount)
                continue;
            if (std::find(selected.begin(), selected.end(), key) != selected.end())
                continue;
            if (selected.size() == capacity) return false;
            selected.push_back(key);
        }
    }
    return !selected.empty();
}

}  // namespace nav_render

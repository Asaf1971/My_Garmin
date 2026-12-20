#include "geometry.h"
#include "tile_cache.h"
#include <algorithm>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

int main() {
    hybrid_map::TileCache<32> cache;
    std::string line;
    while (std::getline(std::cin, line)) {
        std::istringstream input(line);
        char command;
        input >> command;
        if (command == 'R') {
            cache = {};
            std::cout << "OK" << std::endl;
            continue;
        }
        core::RenderSnapshot snapshot;
        int head_up, pan_active, count;
        input >> snapshot.lat >> snapshot.lon >> snapshot.zoom >> snapshot.heading_deg
              >> head_up >> pan_active >> snapshot.pan_offset_px[0]
              >> snapshot.pan_offset_px[1] >> count;
        snapshot.map_orientation = head_up ? "HEAD_UP" : "NORTH_UP";
        snapshot.pan_active = pan_active != 0;
        if (!input || count < 0 || count > 16) return 2;
        std::vector<hybrid_map::CacheKey> keys;
        std::vector<bool> available;
        for (int i = 0; i < count; ++i) {
            int x, y, loaded;
            input >> x >> y >> loaded;
            keys.push_back({snapshot.zoom, x, y});
            available.push_back(loaded != 0);
        }
        if (!input) return 3;
        const auto g = hybrid_map::geometry(snapshot);
        int grid[9];
        std::fill_n(grid, 9, -1);
        std::vector<int> slots;
        int missing = 0;
        for (int i = 0; i < count; ++i) {
            bool hit = false;
            int slot = cache.acquire(keys[i], keys, hit);
            if (slot < 0) return 4;
            if (!hit && available[i]) cache.commit(slot);
            if (!available[i]) { slot = -1; ++missing; }
            slots.push_back(slot);
            int dx = keys[i].x - g.centerX, dy = keys[i].y - g.centerY;
            if (slot >= 0 && dx >= -1 && dx <= 1 && dy >= -1 && dy <= 1)
                grid[(dy + 1) * 3 + dx + 1] = slot;
        }
        unsigned uncovered = 0, selectionGaps = 0;
        const float centerX = static_cast<float>((g.tileX - g.centerX) * hybrid_map::kTileSize);
        const float centerY = static_cast<float>((g.tileY - g.centerY) * hybrid_map::kTileSize);
        const float dxX = static_cast<float>(g.cosine * g.scale);
        const float dxY = static_cast<float>(g.sine * g.scale);
        for (int y = 0; y < hybrid_map::kHeight; ++y) {
            const float sy = static_cast<float>(y - hybrid_map::kHeight / 2);
            const float rowX = centerX - dxY * sy, rowY = centerY + dxX * sy;
            for (int x = 0; x < hybrid_map::kWidth; ++x) {
                const float sx = static_cast<float>(x - hybrid_map::kWidth / 2);
                const auto pixel = hybrid_map::tilePixel(rowX + dxX * sx, rowY + dxY * sx);
                int slot = -1;
                bool selected = false;
                for (int i = 0; i < count; ++i) {
                    if (keys[i].x - g.centerX == pixel.dx && keys[i].y - g.centerY == pixel.dy) {
                        selected = true;
                        break;
                    }
                }
                if (pixel.dx >= -1 && pixel.dx <= 1 && pixel.dy >= -1 && pixel.dy <= 1) {
                    slot = grid[(pixel.dy + 1) * 3 + pixel.dx + 1];
                } else {
                    for (int i = 0; i < count; ++i)
                        if (slots[i] >= 0 && keys[i].x - g.centerX == pixel.dx &&
                            keys[i].y - g.centerY == pixel.dy) { slot = slots[i]; break; }
                }
                if (slot < 0) ++uncovered;
                if (!selected) ++selectionGaps;
            }
        }
        std::cout << g.centerX << '|' << g.centerY << '|' << uncovered << '|' << selectionGaps << '|' << missing
                  << '|' << cache.hits << '|' << cache.misses << '|' << cache.evictions
                  << '|' << cache.pinned_eviction_attempts << std::endl;
    }
}

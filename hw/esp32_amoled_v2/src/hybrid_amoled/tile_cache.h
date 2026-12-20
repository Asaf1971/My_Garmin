#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

namespace hybrid_map {
struct CacheKey {
    int zoom;
    int x;
    int y;
    bool operator==(const CacheKey& other) const {
        return zoom == other.zoom && x == other.x && y == other.y;
    }
};

template <std::size_t Capacity>
class TileCache {
public:
    struct Entry {
        CacheKey key{};
        uint64_t age = 0;
        bool valid = false;
    };
    uint64_t hits = 0, misses = 0, evictions = 0, pinned_eviction_attempts = 0;
    std::array<Entry, Capacity> entries{};

    int acquire(const CacheKey& key, const std::vector<CacheKey>& pinned, bool& hit) {
        for (std::size_t i = 0; i < Capacity; ++i) {
            if (entries[i].valid && entries[i].key == key) {
                ++hits;
                entries[i].age = ++clock_;
                hit = true;
                return static_cast<int>(i);
            }
        }
        ++misses;
        hit = false;
        std::size_t victim = Capacity;
        uint64_t oldest = std::numeric_limits<uint64_t>::max();
        for (std::size_t i = 0; i < Capacity; ++i) {
            if (!entries[i].valid) {
                victim = i;
                break;
            }
            bool is_pinned = false;
            for (const auto& active : pinned)
                if (entries[i].key == active) { is_pinned = true; break; }
            if (!is_pinned && entries[i].age < oldest) {
                oldest = entries[i].age;
                victim = i;
            }
        }
        if (victim == Capacity) return -1;
        if (entries[victim].valid) {
            for (const auto& active : pinned) {
                if (entries[victim].key == active) {
                    ++pinned_eviction_attempts;
                    return -1;
                }
            }
        }
        if (entries[victim].valid) ++evictions;
        entries[victim].valid = false;
        entries[victim].key = key;
        entries[victim].age = ++clock_;
        return static_cast<int>(victim);
    }

    void commit(std::size_t slot) { entries[slot].valid = true; }

private:
    uint64_t clock_ = 0;
};
} // namespace hybrid_map

#pragma once

#include <Arduino.h>
#include <Arduino_GFX_Library.h>
#include <stdint.h>

namespace osm_tile {

constexpr uint16_t kDisplayWidth = 368;
constexpr uint16_t kDisplayHeight = 448;

// Tune these for a different CO5300 module or panel revision.
constexpr uint8_t kCo5300ColumnOffset1 = 16;
constexpr uint8_t kCo5300RowOffset1 = 0;
constexpr uint8_t kCo5300ColumnOffset2 = 0;
constexpr uint8_t kCo5300RowOffset2 = 0;

struct OsmTileConfig {
    uint8_t zoom = 11;
    uint32_t tile_x = 0;
    uint32_t tile_y = 0;
    const char *sd_root_path = "/tiles";
};

class OsmSingleTileRenderer {
public:
    OsmSingleTileRenderer(Arduino_GFX &gfx);

    bool beginSd();
    bool loadAndDisplay(const OsmTileConfig &config);
    void end();

private:
    Arduino_GFX *_gfx;
    uint16_t *_framebuffer = nullptr;

    bool allocateFramebuffer();
    bool resolveAndLoad(const OsmTileConfig &config);
    bool loadPng(const char *path);
    bool loadRawRgb565(const char *path);

public:
    void scaleNearestRow(const uint16_t *source, uint32_t source_width,
                         uint16_t destination_y);
};

} // namespace osm_tile

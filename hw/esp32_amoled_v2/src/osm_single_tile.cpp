#include "osm_single_tile.h"

#include <SD_MMC.h>
#include <esp_heap_caps.h>
#include <PNGdec.h>
#include <HWCDC.h>
#include <new>

extern HWCDC USBSerial;
#define Serial USBSerial

namespace osm_tile {
namespace {

constexpr int kSdClkPin = 2;
constexpr int kSdCmdPin = 1;
constexpr int kSdData0Pin = 3;

OsmSingleTileRenderer *g_activeRenderer = nullptr;
PNG *g_activePng = nullptr;
uint16_t g_sourceHeight = 256;
File g_pngFile;
uint16_t g_pngPixels[1024];

void pngDraw(PNGDRAW *draw) {
    if (!g_activeRenderer || !g_activePng) {
        return;
    }

    g_activePng->getLineAsRGB565(
        draw, g_pngPixels, PNG_RGB565_LITTLE_ENDIAN, 0);

    for (uint16_t destinationY = 0;
         destinationY < kDisplayHeight;
         ++destinationY) {
        const uint32_t sourceY =
            static_cast<uint32_t>(destinationY) * g_sourceHeight /
            kDisplayHeight;
        if (sourceY == static_cast<uint32_t>(draw->y)) {
            g_activeRenderer->scaleNearestRow(
                g_pngPixels, static_cast<uint32_t>(draw->iWidth),
                destinationY);
        }
    }
}

bool validTile(const OsmTileConfig &config) {
    if (config.zoom < 11 || config.zoom > 16) {
        Serial.printf("[MAP] Invalid zoom=%u (expected 11..16)\n",
                      static_cast<unsigned>(config.zoom));
        return false;
    }

    const uint32_t count = 1UL << config.zoom;
    if (config.tile_x >= count || config.tile_y >= count) {
        Serial.printf("[MAP] Tile x/y out of range: z=%u x=%u y=%u (max=%u)\n",
                      static_cast<unsigned>(config.zoom),
                      static_cast<unsigned>(config.tile_x),
                      static_cast<unsigned>(config.tile_y),
                      static_cast<unsigned>(count - 1));
        return false;
    }
    return true;
}

} // namespace

OsmSingleTileRenderer::OsmSingleTileRenderer(Arduino_GFX &gfx)
    : _gfx(&gfx) {}

bool OsmSingleTileRenderer::beginSd() {
    Serial.println("[SD] Initializing SD_MMC 1-bit...");
    SD_MMC.setPins(kSdClkPin, kSdCmdPin, kSdData0Pin);

    if (!SD_MMC.begin("/sdcard", true, false, SDMMC_FREQ_DEFAULT)) {
        Serial.println("[SD] ERROR: mount failed (CLK=GPIO2, CMD=GPIO1, D0=GPIO3)");
        return false;
    }

    uint64_t bytes = SD_MMC.cardSize();
    Serial.printf("[SD] Mounted successfully: %llu bytes\n",
                  static_cast<unsigned long long>(bytes));

    for (const char *root : {"/", "/tiles", "/map_tiles"}) {
        Serial.printf("[SD] Listing %s:\n", root);
        File directory = SD_MMC.open(root);
        if (!directory) {
            Serial.printf("[SD] ERROR: cannot open directory %s\n", root);
            continue;
        }
        if (!directory.isDirectory()) {
            Serial.printf("[SD] ERROR: %s is not a directory\n", root);
            directory.close();
            continue;
        }

        int entries = 0;
        File entry = directory.openNextFile();
        while (entry && entries < 20) {
            Serial.printf("[SD]   %s%s\n",
                          entry.name(),
                          entry.isDirectory() ? "/" : "");
            entry.close();
            entry = directory.openNextFile();
            ++entries;
        }
        directory.close();
        if (entries == 0) {
            Serial.printf("[SD]   %s is empty\n", root);
        }
    }
    return true;
}

bool OsmSingleTileRenderer::allocateFramebuffer() {
    if (_framebuffer) {
        return true;
    }

    const size_t bytes = kDisplayWidth * kDisplayHeight * sizeof(uint16_t);
    _framebuffer = static_cast<uint16_t *>(
        heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));

    if (!_framebuffer) {
        _framebuffer = static_cast<uint16_t *>(ps_malloc(bytes));
    }

    if (!_framebuffer) {
        Serial.printf("[MAP] ERROR: PSRAM framebuffer allocation failed (%u bytes)\n",
                      static_cast<unsigned>(bytes));
        return false;
    }

    Serial.printf("[MAP] PSRAM framebuffer allocated: %u bytes\n",
                  static_cast<unsigned>(bytes));
    return true;
}

bool OsmSingleTileRenderer::loadPng(const char *path) {
    Serial.printf("[MAP] PNG open/read: %s\n", path);
    File file = SD_MMC.open(path, FILE_READ);
    if (!file || file.isDirectory()) {
        Serial.printf("[MAP] ERROR: PNG missing or unreadable: %s\n", path);
        if (file) {
            file.close();
        }
        return false;
    }

    const size_t size = file.size();
    file.close();
    Serial.printf("[MAP] PNG file opened: %s (%u bytes)\n",
                  path, static_cast<unsigned>(size));

    PNG *png = static_cast<PNG *>(ps_malloc(sizeof(PNG)));
    if (!png) {
        Serial.printf("[MAP] ERROR: PSRAM PNG decoder allocation failed (%u bytes)\n",
                      static_cast<unsigned>(sizeof(PNG)));
        return false;
    }
    new (png) PNG();

    g_activePng = png;
    g_activeRenderer = this;

    const int openResult = png->open(
        path,
        [](const char *filename, int32_t *fileSize) -> void * {
            g_pngFile = SD_MMC.open(filename, FILE_READ);
            if (!g_pngFile || g_pngFile.isDirectory()) {
                Serial.printf("[MAP] PNG open callback failed: %s\n", filename);
                if (g_pngFile) {
                    g_pngFile.close();
                }
                return nullptr;
            }
            *fileSize = g_pngFile.size();
            return &g_pngFile;
        },
        [](void *handle) {
            (void)handle;
            g_pngFile.close();
        },
        [](PNGFILE *handle, uint8_t *buffer, int32_t length) -> int32_t {
            (void)handle;
            return g_pngFile ? g_pngFile.read(buffer, length) : 0;
        },
        [](PNGFILE *handle, int32_t position) -> int32_t {
            (void)handle;
            return g_pngFile ? (g_pngFile.seek(position) ? 1 : 0) : 0;
        },
        pngDraw);

    if (openResult != PNG_SUCCESS) {
        Serial.printf("[MAP] ERROR: PNG decode setup failed (code=%d): %s\n",
                      openResult, path);
        g_activePng = nullptr;
        g_activeRenderer = nullptr;
        png->~PNG();
        heap_caps_free(png);
        return false;
    }

    const int16_t sourceWidth = png->getWidth();
    const int16_t sourceHeight = png->getHeight();
    g_sourceHeight = static_cast<uint16_t>(sourceHeight);
    Serial.printf("[MAP] PNG decoded header: %dx%d, %d bpp\n",
                  sourceWidth, sourceHeight, png->getBpp());

    if (sourceWidth <= 0 || sourceHeight <= 0 ||
        sourceWidth > static_cast<int16_t>(sizeof(g_pngPixels) / sizeof(g_pngPixels[0]))) {
        Serial.printf("[MAP] ERROR: Unsupported PNG dimensions %dx%d\n",
                      sourceWidth, sourceHeight);
        png->close();
        g_activePng = nullptr;
        g_activeRenderer = nullptr;
        png->~PNG();
        heap_caps_free(png);
        return false;
    }

    const unsigned start = millis();
    const int decodeResult = png->decode(nullptr, 0);
    png->close();
    g_activePng = nullptr;
    g_activeRenderer = nullptr;
    png->~PNG();
    heap_caps_free(png);

    if (decodeResult != PNG_SUCCESS) {
        Serial.printf("[MAP] ERROR: PNG decode failed (code=%d): %s\n",
                      decodeResult, path);
        return false;
    }

    Serial.printf("[MAP] PNG decode complete in %lu ms\n",
                  static_cast<unsigned long>(millis() - start));
    return true;
}

void OsmSingleTileRenderer::scaleNearestRow(
    const uint16_t *source, uint32_t source_width, uint16_t destination_y) {
    if (!_framebuffer || source_width == 0) {
        return;
    }

    for (uint16_t x = 0; x < kDisplayWidth; ++x) {
        const uint32_t source_x =
            static_cast<uint32_t>(x) * source_width / kDisplayWidth;
        _framebuffer[destination_y * kDisplayWidth + x] = source[source_x];
    }
}

bool OsmSingleTileRenderer::loadRawRgb565(const char *path) {
    Serial.printf("[MAP] RAW RGB565 open/read: %s\n", path);
    File file = SD_MMC.open(path, FILE_READ);
    if (!file || file.isDirectory()) {
        Serial.printf("[MAP] ERROR: RGB565 file missing or unreadable: %s\n", path);
        if (file) {
            file.close();
        }
        return false;
    }

    const size_t fileSize = file.size();
    const size_t fullScreenSize =
        kDisplayWidth * kDisplayHeight * sizeof(uint16_t);

    if (fileSize == fullScreenSize) {
        if (file.read(reinterpret_cast<uint8_t *>(_framebuffer), fullScreenSize) !=
            fullScreenSize) {
            Serial.println("[MAP] ERROR: Short read for full-screen RGB565 file");
            file.close();
            return false;
        }
        file.close();
        Serial.printf("[MAP] RAW RGB565 loaded full-screen: %u bytes\n",
                      static_cast<unsigned>(fileSize));
        return true;
    }

    constexpr uint32_t sourceWidth = 256;
    constexpr uint32_t sourceHeight = 256;
    if (fileSize != sourceWidth * sourceHeight * sizeof(uint16_t)) {
        Serial.printf("[MAP] ERROR: Invalid RGB565 size=%u (expected %u or %u)\n",
                      static_cast<unsigned>(fileSize),
                      static_cast<unsigned>(sourceWidth * sourceHeight * sizeof(uint16_t)),
                      static_cast<unsigned>(fullScreenSize));
        file.close();
        return false;
    }

    uint16_t *sourceLine = static_cast<uint16_t *>(ps_malloc(sourceWidth * sizeof(uint16_t)));
    if (!sourceLine) {
        Serial.println("[MAP] ERROR: Could not allocate RGB565 source line");
        file.close();
        return false;
    }

    for (uint16_t dstY = 0; dstY < kDisplayHeight; ++dstY) {
        const uint32_t srcY =
            static_cast<uint32_t>(dstY) * sourceHeight / kDisplayHeight;
        if (!file.seek(srcY * sourceWidth * sizeof(uint16_t)) ||
            file.read(reinterpret_cast<uint8_t *>(sourceLine),
                      sourceWidth * sizeof(uint16_t)) !=
                sourceWidth * sizeof(uint16_t)) {
            Serial.printf("[MAP] ERROR: Short/read seek failure at raw row %u\n",
                          static_cast<unsigned>(srcY));
            heap_caps_free(sourceLine);
            file.close();
            return false;
        }
        scaleNearestRow(sourceLine, sourceWidth, dstY);
    }

    heap_caps_free(sourceLine);
    file.close();
    Serial.printf("[MAP] RAW RGB565 256x256 scaled to %dx%d\n",
                  kDisplayWidth, kDisplayHeight);
    return true;
}

bool OsmSingleTileRenderer::resolveAndLoad(const OsmTileConfig &config) {
    char primary[192];
    snprintf(primary, sizeof(primary), "%s/%u/%u/%u",
             config.sd_root_path ? config.sd_root_path : "/map_tiles",
             static_cast<unsigned>(config.zoom),
             static_cast<unsigned>(config.tile_x),
             static_cast<unsigned>(config.tile_y));

    char mapTiles[192];
    char tiles[192];

    const char *basePaths[] = {
        mapTiles,
        tiles,
        primary,
    };
    snprintf(mapTiles, sizeof(mapTiles), "/map_tiles/%u/%u/%u",
             static_cast<unsigned>(config.zoom),
             static_cast<unsigned>(config.tile_x),
             static_cast<unsigned>(config.tile_y));
    snprintf(tiles, sizeof(tiles), "/tiles/%u/%u/%u",
             static_cast<unsigned>(config.zoom),
             static_cast<unsigned>(config.tile_x),
             static_cast<unsigned>(config.tile_y));

    for (const char *base : basePaths) {
        char pngPath[192];
        char binPath[192];
        snprintf(pngPath, sizeof(pngPath), "%s.png", base);
        snprintf(binPath, sizeof(binPath), "%s.bin", base);
        Serial.printf("[MAP] Checking PNG: %s\n", pngPath);
        Serial.printf("[MAP] Checking BIN: %s\n", binPath);

        File pngFile = SD_MMC.open(pngPath, FILE_READ);
        if (pngFile && !pngFile.isDirectory()) {
            Serial.printf("[MAP] PNG exists at %s, size=%u\n",
                          pngPath, static_cast<unsigned>(pngFile.size()));
            pngFile.close();
            Serial.printf("[MAP] Path resolved: %s\n", pngPath);
            return loadPng(pngPath);
        }
        if (pngFile) {
            pngFile.close();
        }

        File binFile = SD_MMC.open(binPath, FILE_READ);
        if (binFile && !binFile.isDirectory()) {
            Serial.printf("[MAP] BIN exists at %s, size=%u\n",
                          binPath, static_cast<unsigned>(binFile.size()));
            binFile.close();
            Serial.printf("[MAP] Path resolved: %s\n", binPath);
            return loadRawRgb565(binPath);
        }
        if (binFile) {
            binFile.close();
        }
    }

    Serial.printf(
        "[MAP] ERROR: Tile not found: /tiles or /map_tiles/z/x/y.png|.bin "
        "(z=%u x=%u y=%u)\n",
        static_cast<unsigned>(config.zoom),
        static_cast<unsigned>(config.tile_x),
        static_cast<unsigned>(config.tile_y));
    return false;
}

bool OsmSingleTileRenderer::loadAndDisplay(const OsmTileConfig &config) {
    if (!validTile(config)) {
        return false;
    }
    if (!allocateFramebuffer()) {
        return false;
    }

    Serial.printf("[MAP] Loading tile z=%u x=%u y=%u\n",
                  static_cast<unsigned>(config.zoom),
                  static_cast<unsigned>(config.tile_x),
                  static_cast<unsigned>(config.tile_y));

    if (!resolveAndLoad(config)) {
        return false;
    }

    const unsigned start = millis();
    _gfx->draw16bitRGBBitmap(0, 0, _framebuffer,
                             kDisplayWidth, kDisplayHeight);
    Serial.printf("[MAP] Display flush complete: %dx%d in %lu ms\n",
                  kDisplayWidth, kDisplayHeight,
                  static_cast<unsigned long>(millis() - start));
    return true;
}

void OsmSingleTileRenderer::end() {
    if (_framebuffer) {
        heap_caps_free(_framebuffer);
        _framebuffer = nullptr;
    }
    g_activePng = nullptr;
    g_activeRenderer = nullptr;
}

} // namespace osm_tile

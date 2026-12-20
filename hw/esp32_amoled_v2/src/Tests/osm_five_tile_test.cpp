#include <Arduino.h>
#include <Arduino_GFX_Library.h>
#include <HWCDC.h>
#include <PNGdec.h>
#include <SD_MMC.h>
#include <Wire.h>
#include <esp_heap_caps.h>
#include <new>

#include "../osm_single_tile.h"
#include "five_tile_motion.h"

HWCDC USBSerial;
#define Serial USBSerial

namespace {
using namespace five_tile;

constexpr uint8_t kZoom = 15;
// Change these to an interior tile for which all four neighbors exist on SD.
constexpr uint32_t kCenterX = 19569;
constexpr uint32_t kCenterY = 13219;
constexpr uint32_t kFrameIntervalMs = 100;
constexpr uint32_t kLogIntervalMs = 1000;
constexpr size_t kTileBytes = kTilePixels * kTilePixels * sizeof(uint16_t);
constexpr size_t kFrameBytes = kWidth * kHeight * sizeof(uint16_t);

struct Tile {
    const char *name;
    int dx;
    int dy;
    uint16_t *pixels;
};

Tile tiles[] = {
    {"CENTER", 0, 0, nullptr}, {"TOP", 0, -1, nullptr},
    {"BOTTOM", 0, 1, nullptr}, {"RIGHT", 1, 0, nullptr},
    {"LEFT", -1, 0, nullptr},
};
constexpr unsigned kTileCount = sizeof(tiles) / sizeof(tiles[0]);

Arduino_DataBus *bus = nullptr;
Arduino_CO5300 *gfx = nullptr;
uint16_t *frame = nullptr;
bool running = false;
unsigned legIndex = 0;
uint32_t runStartMs = 0;
uint32_t legStartMs = 0;
uint32_t lastFrameMs = 0;
uint32_t lastLogMs = 0;
uint64_t flushTotalUs = 0;
uint32_t flushMaxUs = 0;
uint32_t frameCount = 0;
uint64_t uncoveredTotal = 0;
uint32_t uncoveredMax = 0;
uint32_t framesWithGaps = 0;

struct FrameResult {
    unsigned active;
    uint32_t uncovered;
};

PNG *activePng = nullptr;
Tile *activeTile = nullptr;
File pngFile;
uint8_t decodedRows[kTilePixels];
unsigned decodedRowCount = 0;
uint32_t pngReadUs = 0;
uint32_t pngReadBytes = 0;

void pngDraw(PNGDRAW *draw) {
    if (!activePng || !activeTile || draw->y < 0 ||
        draw->y >= kTilePixels || draw->iWidth != kTilePixels) {
        return;
    }
    activePng->getLineAsRGB565(
        draw, activeTile->pixels + draw->y * kTilePixels,
        PNG_RGB565_LITTLE_ENDIAN, 0);
    if (!decodedRows[draw->y]) {
        decodedRows[draw->y] = 1;
        ++decodedRowCount;
    }
}

bool loadPng(const char *path, Tile &tile) {
    PNG *png = static_cast<PNG *>(ps_malloc(sizeof(PNG)));
    if (!png) {
        Serial.println("[LOAD] ERROR decoder_psram_allocation");
        return false;
    }
    new (png) PNG();
    activePng = png;
    activeTile = &tile;
    memset(decodedRows, 0, sizeof(decodedRows));
    decodedRowCount = 0;
    pngReadUs = 0;
    pngReadBytes = 0;
    const uint32_t openStart = micros();
    const int openResult = png->open(
        path,
        [](const char *name, int32_t *size) -> void * {
            pngFile = SD_MMC.open(name, FILE_READ);
            if (!pngFile || pngFile.isDirectory()) {
                if (pngFile) pngFile.close();
                return nullptr;
            }
            *size = pngFile.size();
            return &pngFile;
        },
        [](void *) { pngFile.close(); },
        [](PNGFILE *, uint8_t *buffer, int32_t length) -> int32_t {
            const uint32_t start = micros();
            const int32_t count = pngFile.read(buffer, length);
            pngReadUs += micros() - start;
            if (count > 0) pngReadBytes += count;
            return count;
        },
        [](PNGFILE *, int32_t offset) -> int32_t {
            const uint32_t start = micros();
            const bool ok = pngFile.seek(offset);
            pngReadUs += micros() - start;
            return ok ? 1 : 0;
        },
        pngDraw);
    const uint32_t openUs = micros() - openStart;
    bool ok = false;
    uint32_t decodeUs = 0;
    int decodeResult = -1;
    if (openResult == PNG_SUCCESS) {
        if (png->getWidth() == kTilePixels && png->getHeight() == kTilePixels) {
            const uint32_t start = micros();
            decodeResult = png->decode(nullptr, 0);
            decodeUs = micros() - start;
            ok = decodeResult == PNG_SUCCESS && decodedRowCount == kTilePixels;
        } else {
            Serial.printf("[LOAD] ERROR dimensions=%dx%d expected=256x256 path=%s\n",
                          png->getWidth(), png->getHeight(), path);
        }
        png->close();
    } else if (pngFile) {
        pngFile.close();
    }
    Serial.printf("[LOAD] format=png path=%s open_us=%lu decode_wall_us=%lu "
                  "sd_read_seek_us=%lu sd_bytes=%lu rows=%u open_code=%d decode_code=%d ok=%u\n",
                  path, static_cast<unsigned long>(openUs),
                  static_cast<unsigned long>(decodeUs),
                  static_cast<unsigned long>(pngReadUs),
                  static_cast<unsigned long>(pngReadBytes), decodedRowCount,
                  openResult, decodeResult, ok ? 1U : 0U);
    activePng = nullptr;
    activeTile = nullptr;
    png->~PNG();
    heap_caps_free(png);
    return ok;
}

bool loadRaw(const char *path, Tile &tile) {
    const uint32_t start = micros();
    File file = SD_MMC.open(path, FILE_READ);
    if (!file || file.isDirectory()) {
        Serial.printf("[LOAD] ERROR raw_open path=%s\n", path);
        if (file) file.close();
        return false;
    }
    const size_t size = file.size();
    size_t read = 0;
    if (size == kTileBytes) {
        read = file.read(reinterpret_cast<uint8_t *>(tile.pixels), kTileBytes);
    }
    file.close();
    const bool ok = size == kTileBytes && read == kTileBytes;
    Serial.printf("[LOAD] format=rgb565_le path=%s size=%u read=%u "
                  "sd_open_read_us=%lu ok=%u\n", path,
                  static_cast<unsigned>(size), static_cast<unsigned>(read),
                  static_cast<unsigned long>(micros() - start), ok ? 1U : 0U);
    if (!ok) Serial.println("[LOAD] ERROR raw_size_or_short_read expected=131072");
    return ok;
}

bool loadTile(Tile &tile) {
    const uint32_t x = static_cast<uint32_t>(static_cast<int32_t>(kCenterX) + tile.dx);
    const uint32_t y = static_cast<uint32_t>(static_cast<int32_t>(kCenterY) + tile.dy);
    const uint32_t start = millis();
    Serial.printf("[LOAD] begin name=%s z=%u tx=%lu ty=%lu\n", tile.name, kZoom,
                  static_cast<unsigned long>(x), static_cast<unsigned long>(y));
    tile.pixels = static_cast<uint16_t *>(
        heap_caps_malloc(kTileBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!tile.pixels) {
        Serial.printf("[LOAD] ERROR tile_psram_allocation name=%s bytes=%u\n",
                      tile.name, static_cast<unsigned>(kTileBytes));
        return false;
    }
    for (const char *root : {"/map_tiles", "/tiles"}) {
        for (const char *extension : {"png", "bin"}) {
            char path[96];
            snprintf(path, sizeof(path), "%s/%u/%lu/%lu.%s", root, kZoom,
                     static_cast<unsigned long>(x), static_cast<unsigned long>(y), extension);
            if (!SD_MMC.exists(path)) continue;
            const bool ok = extension[0] == 'p' ? loadPng(path, tile) : loadRaw(path, tile);
            Serial.printf("[LOAD] end name=%s z=%u tx=%lu ty=%lu total_ms=%lu ok=%u\n",
                          tile.name, kZoom, static_cast<unsigned long>(x),
                          static_cast<unsigned long>(y),
                          static_cast<unsigned long>(millis() - start), ok ? 1U : 0U);
            return ok;
        }
    }
    Serial.printf("[LOAD] ERROR tile_missing z=%u tx=%lu ty=%lu roots=/map_tiles,/tiles\n",
                  kZoom, static_cast<unsigned long>(x), static_cast<unsigned long>(y));
    return false;
}

void releaseMemory() {
    for (Tile &tile : tiles) {
        if (tile.pixels) heap_caps_free(tile.pixels);
        tile.pixels = nullptr;
    }
    if (frame) heap_caps_free(frame);
    frame = nullptr;
}

void logCache() {
    for (const Tile &tile : tiles) {
        Serial.printf("[CACHE] name=%s z=%u tx=%lu ty=%lu psram=%u\n",
                      tile.name, kZoom,
                      static_cast<unsigned long>(static_cast<int32_t>(kCenterX) + tile.dx),
                      static_cast<unsigned long>(static_cast<int32_t>(kCenterY) + tile.dy),
                      tile.pixels ? 1U : 0U);
    }
}

FrameResult render(Point offset, float heading) {
    unsigned active = 0;
    uint32_t missing = 0;
    const Rotation rotation = rotationForHeading(heading);
    for (int y = 0; y < kHeight; ++y) {
        for (int x = 0; x < kWidth; ++x) {
            const Point world = worldPosition(x, y, offset, rotation);
            const int dx = tileOffset(world.x);
            const int dy = tileOffset(world.y);
            const int sourceX = tilePixel(world.x, dx);
            const int sourceY = tilePixel(world.y, dy);
            uint16_t color = BLACK;
            bool found = false;
            for (unsigned i = 0; i < kTileCount; ++i) {
                if (tiles[i].dx == dx && tiles[i].dy == dy &&
                    sourceX >= 0 && sourceX < kTilePixels &&
                    sourceY >= 0 && sourceY < kTilePixels) {
                    color = tiles[i].pixels[sourceY * kTilePixels + sourceX];
                    active |= 1U << i;
                    found = true;
                    break;
                }
            }
            if (!found) ++missing;
            frame[y * kWidth + x] = color;
        }
    }
    const uint32_t start = micros();
    gfx->draw16bitRGBBitmap(0, 0, frame, kWidth, kHeight);
    const uint32_t flushUs = micros() - start;
    flushTotalUs += flushUs;
    if (flushUs > flushMaxUs) flushMaxUs = flushUs;
    ++frameCount;
    uncoveredTotal += missing;
    if (missing > uncoveredMax) uncoveredMax = missing;
    if (missing) ++framesWithGaps;
    Serial.printf("[FRAME] leg=%u/%u orientation=HEAD_UP offset_px=(%d,%d) "
                  "heading_deg=%.2f normalized_deg=%.2f active_mask=0x%02x "
                  "uncovered_pixels=%lu flush_us=%lu\n",
                  legIndex + 1, kLegCount, offset.x, offset.y,
                  static_cast<double>(heading),
                  static_cast<double>(normalizedHeadingDegrees(heading)), active,
                  static_cast<unsigned long>(missing), static_cast<unsigned long>(flushUs));
    return {active, missing};
}

void logProgress(const char *event, Point offset, uint32_t elapsed, float heading,
                 const FrameResult &result) {
    const Leg &leg = kLegs[legIndex];
    Serial.printf("[MOTION] event=%s leg=%u/%u name=%s run_ms=%lu leg_ms=%lu "
                  "planned_ms=%lu offset_px=(%d,%d) target_px=(%d,%d) "
                  "orientation=HEAD_UP scale=2x heading_deg=%.2f normalized_deg=%.2f "
                  "active_mask=0x%02x uncovered_pixels=%lu\n",
                  event, legIndex + 1, kLegCount, leg.name,
                  static_cast<unsigned long>(millis() - runStartMs),
                  static_cast<unsigned long>(elapsed),
                  static_cast<unsigned long>(leg.durationMs), offset.x, offset.y,
                  leg.to.x, leg.to.y, static_cast<double>(heading),
                  static_cast<double>(normalizedHeadingDegrees(heading)), result.active,
                  static_cast<unsigned long>(result.uncovered));
    for (unsigned i = 0; i < kTileCount; ++i) {
        if (result.active & (1U << i)) {
            Serial.printf("[ACTIVE] name=%s z=%u tx=%lu ty=%lu\n", tiles[i].name,
                          kZoom,
                          static_cast<unsigned long>(static_cast<int32_t>(kCenterX) + tiles[i].dx),
                          static_cast<unsigned long>(static_cast<int32_t>(kCenterY) + tiles[i].dy));
        }
    }
}

void logLegStats() {
    Serial.printf("[DISPLAY] event=LEG_SUMMARY leg=%u/%u name=%s frames=%lu "
                  "uncovered_pixels_total=%llu uncovered_pixels_max=%lu "
                  "frames_with_gaps=%lu flush_avg_us=%lu flush_max_us=%lu\n",
                  legIndex + 1, kLegCount, kLegs[legIndex].name,
                  static_cast<unsigned long>(frameCount),
                  static_cast<unsigned long long>(uncoveredTotal),
                  static_cast<unsigned long>(uncoveredMax),
                  static_cast<unsigned long>(framesWithGaps),
                  static_cast<unsigned long>(frameCount ? flushTotalUs / frameCount : 0),
                  static_cast<unsigned long>(flushMaxUs));
    flushTotalUs = 0;
    flushMaxUs = frameCount = 0;
    uncoveredTotal = 0;
    uncoveredMax = framesWithGaps = 0;
}

bool wakeDisplay() {
    Wire.begin(15, 14, 400000);
    Wire.beginTransmission(0x20);
    Wire.write(0x03);
    Wire.write(0x00);
    if (Wire.endTransmission(true) != 0) return false;
    delay(20);
    Wire.beginTransmission(0x20);
    Wire.write(0x01);
    Wire.write(0xFF);
    return Wire.endTransmission(true) == 0;
}
} // namespace

void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.printf("[BOOT] test=osm_five_tile zoom=%u orientation=HEAD_UP "
                  "psram_bytes=%u\n", kZoom, static_cast<unsigned>(ESP.getPsramSize()));
    if (kCenterX == 0 || kCenterY == 0 ||
        kCenterX >= (1UL << kZoom) - 1 || kCenterY >= (1UL << kZoom) - 1) {
        Serial.println("[BOOT] ERROR center_requires_four_valid_neighbors");
        return;
    }
    if (!wakeDisplay()) {
        Serial.println("[DISPLAY] ERROR wake_failed");
        return;
    }
    bus = new Arduino_ESP32QSPI(12, 11, 4, 5, 6, 7);
    gfx = new Arduino_CO5300(bus, GFX_NOT_DEFINED, 0, false,
        kWidth, kHeight, osm_tile::kCo5300ColumnOffset1,
        osm_tile::kCo5300RowOffset1, osm_tile::kCo5300ColumnOffset2,
        osm_tile::kCo5300RowOffset2);
    if (!gfx->begin()) {
        Serial.println("[DISPLAY] ERROR initialization_failed");
        return;
    }
    bus->writeCommand(0x29);
    bus->writeCommand(0x51);
    bus->write(0xFF);
    gfx->setBrightness(200);
    osm_tile::OsmSingleTileRenderer sd(*gfx);
    if (!sd.beginSd()) {
        Serial.println("[BOOT] ERROR sd_unavailable");
        return;
    }
    frame = static_cast<uint16_t *>(
        heap_caps_malloc(kFrameBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!frame) {
        Serial.printf("[BOOT] ERROR framebuffer_psram_allocation bytes=%u\n",
                      static_cast<unsigned>(kFrameBytes));
        return;
    }
    for (Tile &tile : tiles) {
        if (!loadTile(tile)) {
            Serial.println("[BOOT] ERROR tile_load_failed test_not_started");
            releaseMemory();
            gfx->fillScreen(RED);
            return;
        }
    }
    logCache();
    runStartMs = millis();
    const FrameResult result = render({0, 0}, 0.0f);
    legStartMs = millis();
    lastFrameMs = lastLogMs = legStartMs;
    logProgress("START_CENTER", {0, 0}, 0, 0.0f, result);
    logProgress("LEG_START", {0, 0}, 0, 0.0f, result);
    running = true;
}

void loop() {
    if (!running) {
        delay(100);
        return;
    }
    const uint32_t now = millis();
    if (now - lastFrameMs < kFrameIntervalMs) {
        delay(1);
        return;
    }
    lastFrameMs = now;
    const uint32_t elapsed = now - legStartMs;
    const Point offset = position(kLegs[legIndex], elapsed);
    const float heading = headingDegrees(legIndex, elapsed);
    const FrameResult result = render(offset, heading);
    if (elapsed >= kLegs[legIndex].durationMs) {
        logProgress("LEG_END", offset, elapsed, heading, result);
        logLegStats();
        logCache();
        ++legIndex;
        if (legIndex == kLegCount) {
            Serial.printf("[MOTION] event=COMPLETE total_ms=%lu planned_ms=%lu "
                          "offset_px=(%d,%d) orientation=HEAD_UP heading_deg=%.2f "
                          "normalized_deg=%.2f active_mask=0x%02x uncovered_pixels=%lu\n",
                          static_cast<unsigned long>(millis() - runStartMs),
                          static_cast<unsigned long>(totalDurationMs()),
                          offset.x, offset.y, static_cast<double>(heading),
                          static_cast<double>(normalizedHeadingDegrees(heading)),
                          result.active, static_cast<unsigned long>(result.uncovered));
            logCache();
            running = false;
            return;
        }
        legStartMs = millis();
        lastLogMs = legStartMs;
        logProgress("LEG_START", offset, 0, heading, result);
        logCache();
    } else if (now - lastLogMs >= kLogIntervalMs) {
        lastLogMs = now;
        logProgress("PROGRESS", offset, elapsed, heading, result);
    }
}

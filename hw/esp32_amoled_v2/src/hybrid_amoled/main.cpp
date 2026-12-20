#include <Arduino.h>
#include <Arduino_GFX_Library.h>
#include <HWCDC.h>
#include <PNGdec.h>
#include <SD_MMC.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include <esp_heap_caps.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <new>
#include <string>
#include <unistd.h>

#include "comm_and_io.h"
#include "geometry.h"
#include "tile_cache.h"
#include "../osm_single_tile.h"
#if __has_include("../navigation/imoled_config.h")
#include "../navigation/imoled_config.h"
#else
#include "../navigation/imoled_config.example.h"
#endif

HWCDC USBSerial;
#define Serial USBSerial

namespace {
using hybrid_map::kWidth;
using hybrid_map::kHeight;
using hybrid_map::kTileSize;
constexpr size_t kTileBytes = kTileSize * kTileSize * sizeof(uint16_t);
#ifndef HYBRID_CACHE_CAP
#define HYBRID_CACHE_CAP 32
#endif
constexpr size_t kCacheCap = HYBRID_CACHE_CAP;
constexpr size_t kMaxRenderTiles = 16;
static_assert(kCacheCap >= kMaxRenderTiles, "cache must fit the render set");
#ifndef HYBRID_DIRECTIONAL_PREFETCH
#define HYBRID_DIRECTIONAL_PREFETCH 0
#endif
constexpr char kLogPath[] = "/sdcard/hybrid_rx.jsonl";

struct Tile {
    uint16_t* pixels = nullptr;
    int x = 0;
    int y = 0;
    bool loaded = false;
};
Tile tiles[kCacheCap];
hybrid_map::TileCache<kCacheCap> tileCache;
std::vector<int> renderSlots;
std::vector<hybrid_map::CacheKey> pinnedTiles;
int previousCenterX = -1, previousCenterY = -1, previousZoom = -1;
uint16_t* frame = nullptr;
Arduino_CO5300* gfx = nullptr;
WiFiUDP udp;
bool listening = false;
bool logging_ok = true;
bool ready = false;
const char* boot_error = nullptr;
uint32_t lastStatusMs = 0;
uint32_t currentBoot = 0;
uint64_t lastSeq = 0;
bool haveSequence = false;

void failBoot(const char* error) {
    boot_error = error;
    Serial.println(error);
}

PNG* activePng = nullptr;
Tile* activeTile = nullptr;
File pngFile;
bool rows[kTileSize];
unsigned rowCount = 0;

void pngDraw(PNGDRAW* draw) {
    if (!activePng || !activeTile || draw->y < 0 || draw->y >= kTileSize ||
        draw->iWidth != kTileSize) return;
    activePng->getLineAsRGB565(draw, activeTile->pixels + draw->y * kTileSize,
                               PNG_RGB565_LITTLE_ENDIAN, 0);
    if (!rows[draw->y]) {
        rows[draw->y] = true;
        ++rowCount;
    }
}

bool loadPng(const char* path, Tile& tile) {
    void* memory = ps_malloc(sizeof(PNG));
    if (!memory) return false;
    PNG* png = new (memory) PNG();
    activePng = png;
    activeTile = &tile;
    memset(rows, 0, sizeof(rows));
    rowCount = 0;
    int result = png->open(path,
        [](const char* name, int32_t* size) -> void* {
            pngFile = SD_MMC.open(name, FILE_READ);
            if (!pngFile || pngFile.isDirectory()) {
                if (pngFile) pngFile.close();
                return nullptr;
            }
            *size = pngFile.size();
            return &pngFile;
        },
        [](void*) { pngFile.close(); },
        [](PNGFILE*, uint8_t* buffer, int32_t length) -> int32_t {
            return pngFile.read(buffer, length);
        },
        [](PNGFILE*, int32_t offset) -> int32_t { return pngFile.seek(offset) ? 1 : 0; },
        pngDraw);
    bool ok = false;
    if (result == PNG_SUCCESS) {
        if (png->getWidth() == kTileSize && png->getHeight() == kTileSize)
            ok = png->decode(nullptr, 0) == PNG_SUCCESS && rowCount == kTileSize;
        png->close();
    } else if (pngFile) {
        pngFile.close();
    }
    activePng = nullptr;
    activeTile = nullptr;
    png->~PNG();
    heap_caps_free(png);
    return ok;
}

bool loadTile(Tile& tile, int zoom, int x, int y) {
    tile.x = x;
    tile.y = y;
    tile.loaded = false;
    const int count = 1 << zoom;
    if (x < 0 || y < 0 || x >= count || y >= count) return false;
    for (const char* root : {"/map_tiles", "/tiles"}) {
        for (const char* ext : {"png", "bin"}) {
            char path[80];
            snprintf(path, sizeof(path), "%s/%d/%d/%d.%s", root, zoom, x, y, ext);
            if (!SD_MMC.exists(path)) continue;
            if (ext[0] == 'p') {
                tile.loaded = loadPng(path, tile);
            } else {
                File file = SD_MMC.open(path, FILE_READ);
                if (file && !file.isDirectory() && file.size() == kTileBytes)
                    tile.loaded = file.read(reinterpret_cast<uint8_t*>(tile.pixels), kTileBytes) == kTileBytes;
                if (file) file.close();
            }
            if (!tile.loaded) Serial.printf("[TILE] ERROR load %s\n", path);
            return tile.loaded;
        }
    }
    Serial.printf("[TILE] missing z=%d x=%d y=%d\n", zoom, x, y);
    return false;
}

struct RenderResult {
    int centerX;
    int centerY;
    unsigned uncovered;
    uint32_t flushUs;
};

int acquireTile(const hybrid_map::CacheKey& key) {
    bool hit = false;
    const int slot = tileCache.acquire(key, pinnedTiles, hit);
    if (slot < 0) {
        Serial.println("[CACHE] ERROR no unpinned slot");
        return -1;
    }
    if (!hit) {
        if (!loadTile(tiles[slot], key.zoom, key.x, key.y)) return -1;
        tileCache.commit(static_cast<size_t>(slot));
    }
    return slot;
}

void updateTiles(int zoom, int cx, int cy, const std::vector<core::TileKey>& keys, bool absolute) {
    pinnedTiles.clear();
    std::vector<hybrid_map::CacheKey> positions;
    for (const auto& key : keys) {
        auto position = absolute
            ? hybrid_map::TilePosition{std::get<1>(key), std::get<2>(key), true}
            : hybrid_map::resolveTile(key, keys[0], cx, cy, zoom);
        hybrid_map::CacheKey id{zoom, position.x, position.y};
        if (!position.valid) {
            Serial.printf("[TILE] out of bounds key=%d,%d,%d\n",
                          std::get<0>(key), std::get<1>(key), std::get<2>(key));
            id.zoom = -1;
        } else {
            pinnedTiles.push_back(id);
        }
        positions.push_back(id);
    }
    renderSlots.clear();
    for (const auto& key : positions)
        renderSlots.push_back(key.zoom < 0 ? -1 : acquireTile(key));
}

RenderResult render(const core::RenderSnapshot& snapshot, const std::vector<core::TileKey>& keys, bool absolute) {
    const hybrid_map::Geometry g = hybrid_map::geometry(snapshot);
    const int cx = g.centerX;
    const int cy = g.centerY;
    updateTiles(snapshot.zoom, cx, cy, keys, absolute);
    int tileGrid[9];
    std::fill_n(tileGrid, 9, -1);
    for (size_t i = 0; i < keys.size(); ++i) {
        const int slot = renderSlots[i];
        if (slot < 0) continue;
        const int dx = tiles[slot].x - cx;
        const int dy = tiles[slot].y - cy;
        if (dx >= -1 && dx <= 1 && dy >= -1 && dy <= 1)
            tileGrid[(dy + 1) * 3 + dx + 1] = slot;
    }
    unsigned uncovered = 0;
    const float centerX = static_cast<float>((g.tileX - cx) * kTileSize);
    const float centerY = static_cast<float>((g.tileY - cy) * kTileSize);
    const float dxX = static_cast<float>(g.cosine * g.scale);
    const float dxY = static_cast<float>(g.sine * g.scale);
    for (int y = 0; y < kHeight; ++y) {
        const float sy = static_cast<float>(y - kHeight / 2);
        const float rowX = centerX - dxY * sy;
        const float rowY = centerY + dxX * sy;
        for (int x = 0; x < kWidth; ++x) {
            const float sx = static_cast<float>(x - kWidth / 2);
            const auto pixel = hybrid_map::tilePixel(rowX + dxX * sx, rowY + dxY * sx);
            uint16_t color = BLACK;
            int tile = -1;
            if (pixel.dx >= -1 && pixel.dx <= 1 && pixel.dy >= -1 && pixel.dy <= 1) {
                tile = tileGrid[(pixel.dy + 1) * 3 + pixel.dx + 1];
            } else {
                for (size_t i = 0; i < keys.size(); ++i) {
                    const int slot = renderSlots[i];
                    if (slot >= 0 && tiles[slot].x - cx == pixel.dx &&
                        tiles[slot].y - cy == pixel.dy) {
                        tile = slot;
                        break;
                    }
                }
            }
            if (tile >= 0) color = tiles[tile].pixels[pixel.offset];
            else ++uncovered;
            frame[y * kWidth + x] = color;
        }
    }
    constexpr int radius = 7;
    const hybrid_map::Point position = hybrid_map::positionOnScreen(snapshot, g);
    if (position.x >= -radius && position.x < kWidth + radius &&
        position.y >= -radius && position.y < kHeight + radius) {
        const int centerX = static_cast<int>(std::lround(position.x));
        const int centerY = static_cast<int>(std::lround(position.y));
        for (int dy = -radius; dy <= radius; ++dy) {
            for (int dx = -radius; dx <= radius; ++dx) {
                const int x = centerX + dx;
                const int y = centerY + dy;
                if (dx * dx + dy * dy <= radius * radius &&
                    x >= 0 && x < kWidth && y >= 0 && y < kHeight)
                    frame[y * kWidth + x] = GREEN;
            }
        }
    }
    gfx->setBrightness(static_cast<uint8_t>(snapshot.brightness_pct * 255 / 100));
    const uint32_t start = micros();
    gfx->draw16bitRGBBitmap(0, 0, frame, kWidth, kHeight);
    const uint32_t flushUs = micros() - start;
#if HYBRID_DIRECTIONAL_PREFETCH
    if (previousZoom == snapshot.zoom && (cx != previousCenterX || cy != previousCenterY)) {
        const int x = cx + (cx > previousCenterX ? 1 : cx < previousCenterX ? -1 : 0);
        const int y = cy + (cy > previousCenterY ? 1 : cy < previousCenterY ? -1 : 0);
        const int count = 1 << snapshot.zoom;
        if (x >= 0 && x < count && y >= 0 && y < count)
            acquireTile({snapshot.zoom, x, y});
    }
#endif
    previousZoom = snapshot.zoom;
    previousCenterX = cx;
    previousCenterY = cy;
    return {cx, cy, uncovered, flushUs};
}

bool writeText(FILE* file, const char* text) {
    const size_t size = strlen(text);
    return fwrite(text, 1, size, file) == size;
}

bool writeEscaped(FILE* file, const uint8_t* data, size_t size) {
    for (size_t i = 0; i < size; ++i) {
        const unsigned char c = data[i];
        if (c == '"' || c == '\\') {
            const char escaped[] = {'\\', static_cast<char>(c)};
            if (fwrite(escaped, 1, 2, file) != 2) return false;
        } else if (c < 32 || c >= 127) {
            char escaped[7];
            snprintf(escaped, sizeof(escaped), "\\u%04x", c);
            if (!writeText(file, escaped)) return false;
        } else if (fputc(c, file) == EOF) return false;
    }
    return true;
}

void receivePacket(int length) {
    const uint32_t startedUs = micros();
    FILE* log = fopen(kLogPath, "ab");
    if (!log) {
        Serial.println("[LOG] ERROR open; receiver stopped to avoid unlogged packets");
        logging_ok = false;
        return;
    }
    const uint32_t rxMs = millis();
    char header[64];
    snprintf(header, sizeof(header), "{\"rx_ms\":%lu,\"raw\":\"", static_cast<unsigned long>(rxMs));
    bool ok = writeText(log, header);
    std::string data;
    if (length <= 8192) data.reserve(length);
    uint8_t bytes[256];
    int remaining = length;
    while (remaining > 0) {
        int n = udp.read(bytes, min(remaining, static_cast<int>(sizeof(bytes))));
        if (n <= 0) {
            ok = false;
            break;
        }
        if (ok) ok = writeEscaped(log, bytes, n);
        if (length <= 8192) data.append(reinterpret_cast<const char*>(bytes), n);
        remaining -= n;
    }
    core::UdpIngressResult result;
    std::string error;
    core::UdpIngress ingress(core::UdpIngressMode::HYBRID_SNAPSHOT);
    bool parsed = length <= 8192 && remaining == 0 && ingress.parse(data, 0, 0, result, error);
    if (length > 8192) error = "datagram exceeds 8192 bytes";
    else if (remaining != 0) error = "datagram read failed";
    bool applied = false;
    RenderResult execution{};
    uint32_t renderUs = 0;
    if (parsed) {
        if (haveSequence && result.boot_id == currentBoot && result.seq <= lastSeq) {
            error = "duplicate or stale sequence";
        } else {
            currentBoot = result.boot_id;
            lastSeq = result.seq;
            haveSequence = true;
            const uint32_t renderStart = micros();
            const bool absolute = result.render_tiles.has_value();
            const auto& wanted = absolute ? *result.render_tiles : result.active_tiles;
            execution = render(*result.snapshot, wanted, absolute);
            renderUs = micros() - renderStart;
            applied = true;
        }
    }
    if (ok) ok = writeText(log, "\",\"parse_ok\":");
    if (ok) ok = writeText(log, parsed ? "true" : "false");
    if (ok) ok = writeText(log, ",\"applied\":");
    if (ok) ok = writeText(log, applied ? "true" : "false");
    if (ok && parsed) {
        char buffer[400];
        const auto& s = *result.snapshot;
        snprintf(buffer, sizeof(buffer),
            ",\"boot_id\":%lu,\"seq\":%llu,\"zoom\":%d,\"heading_deg\":%.17g,"
            "\"map_orientation\":\"%s\",\"pan_active\":%s,\"pan_offset_px\":[%.17g,%.17g],\"active_tiles\":[",
            static_cast<unsigned long>(result.boot_id), static_cast<unsigned long long>(result.seq),
            s.zoom, s.heading_deg, s.map_orientation.c_str(), s.pan_active ? "true" : "false",
            s.pan_offset_px[0], s.pan_offset_px[1]);
        ok = writeText(log, buffer);
        for (size_t i = 0; ok && i < result.active_tiles.size(); ++i) {
            const auto& key = result.active_tiles[i];
            snprintf(buffer, sizeof(buffer), "%s[%d,%d,%d]", i ? "," : "",
                     std::get<0>(key), std::get<1>(key), std::get<2>(key));
            ok = writeText(log, buffer);
        }
        if (ok) ok = writeText(log, "]");
        if (ok && applied) {
            snprintf(buffer, sizeof(buffer), ",\"osm_center\":[%d,%d,%d],\"uncovered_pixels\":%u,"
                     "\"render_us\":%lu,\"flush_us\":%lu,\"cache_hits\":%llu,\"cache_misses\":%llu,"
                     "\"cache_evictions\":%llu,\"pinned_eviction_attempts\":%llu,\"osm_tiles\":[", s.zoom,
                     execution.centerX, execution.centerY, execution.uncovered,
                     static_cast<unsigned long>(renderUs), static_cast<unsigned long>(execution.flushUs),
                     static_cast<unsigned long long>(tileCache.hits),
                     static_cast<unsigned long long>(tileCache.misses),
                     static_cast<unsigned long long>(tileCache.evictions),
                     static_cast<unsigned long long>(tileCache.pinned_eviction_attempts));
            ok = writeText(log, buffer);
            const auto& wanted = result.render_tiles ? *result.render_tiles : result.active_tiles;
            for (size_t i = 0; ok && i < wanted.size(); ++i) {
                const int slot = renderSlots[i];
                snprintf(buffer, sizeof(buffer), "%s{\"z\":%d,\"x\":%d,\"y\":%d,\"loaded\":%s}",
                         i ? "," : "", s.zoom,
                         slot >= 0 ? tiles[slot].x : -1, slot >= 0 ? tiles[slot].y : -1,
                         slot >= 0 ? "true" : "false");
                ok = writeText(log, buffer);
            }
            if (ok) ok = writeText(log, "]");
        }
    } else if (ok) {
        ok = writeText(log, ",\"boot_id\":null,\"seq\":null");
    }
    if (ok) ok = writeText(log, ",\"error\":\"");
    if (ok) ok = writeEscaped(log, reinterpret_cast<const uint8_t*>(error.data()), error.size());
    if (ok) ok = writeText(log, "\"}\n");
    const uint32_t syncStart = micros();
    if (fflush(log) != 0) ok = false;
    if (fsync(fileno(log)) != 0) ok = false;
    if (fclose(log) != 0) ok = false;
    if (!ok) {
        Serial.println("[LOG] ERROR write; receiver stopped to avoid unlogged packets");
        logging_ok = false;
    } else {
        const uint32_t finishedUs = micros();
        const uint32_t totalUs = finishedUs - startedUs;
        Serial.printf("[RX] bytes=%d parse_ok=%u applied=%u seq=%llu render_us=%lu sync_us=%lu total_us=%lu over_budget=%u error=%s\n",
                      length, parsed, applied, static_cast<unsigned long long>(result.seq),
                      static_cast<unsigned long>(renderUs), static_cast<unsigned long>(finishedUs - syncStart),
                      static_cast<unsigned long>(totalUs), totalUs >= 500000, error.c_str());
    }
}
} // namespace

void setup() {
    Serial.begin(115200);
    delay(1000);
    Wire.begin(15, 14, 400000);
    Wire.beginTransmission(0x20);
    Wire.write(0x03); Wire.write(0x00);
    if (Wire.endTransmission(true) != 0) { failBoot("[DISPLAY] ERROR wake"); return; }
    Wire.beginTransmission(0x20);
    Wire.write(0x01); Wire.write(0xff);
    if (Wire.endTransmission(true) != 0) { failBoot("[DISPLAY] ERROR power"); return; }
    auto* bus = new Arduino_ESP32QSPI(12, 11, 4, 5, 6, 7);
    gfx = new Arduino_CO5300(bus, GFX_NOT_DEFINED, 0, false, kWidth, kHeight, 16, 0, 0, 0);
    if (!gfx || !gfx->begin()) { failBoot("[DISPLAY] ERROR init"); return; }
    bus->writeCommand(0x29);
    bus->writeCommand(0x51);
    bus->write(0xff);
    gfx->fillScreen(BLACK);
    osm_tile::OsmSingleTileRenderer sd(*gfx);
    if (!sd.beginSd()) { failBoot("[BOOT] ERROR SD required for RX log"); return; }
    frame = static_cast<uint16_t*>(heap_caps_malloc(kWidth * kHeight * sizeof(uint16_t),
                                                     MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    for (Tile& tile : tiles)
        tile.pixels = static_cast<uint16_t*>(heap_caps_malloc(kTileBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    Serial.printf("[CACHE] cap=%u tile_bytes=%u framebuffer_bytes=%u prefetch=%u\n",
                  static_cast<unsigned>(kCacheCap), static_cast<unsigned>(kTileBytes),
                  static_cast<unsigned>(kWidth * kHeight * sizeof(uint16_t)),
                  static_cast<unsigned>(HYBRID_DIRECTIONAL_PREFETCH));
    if (!frame) { failBoot("[BOOT] ERROR framebuffer PSRAM"); return; }
    for (const Tile& tile : tiles)
        if (!tile.pixels) { failBoot("[BOOT] ERROR tile PSRAM"); return; }
    FILE* test = fopen(kLogPath, "ab");
    if (!test) { failBoot("[BOOT] ERROR RX log not writable"); return; }
    if (fclose(test) != 0) { failBoot("[BOOT] ERROR RX log close"); return; }
    if (!kWifiSsid[0] || strcmp(kWifiSsid, "YOUR_WIFI_SSID") == 0) {
        failBoot("[BOOT] ERROR Wi-Fi not configured");
        return;
    }
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.begin(kWifiSsid, kWifiPassword);
    ready = true;
    Serial.println("[WIFI] connecting");
}

void loop() {
    const uint32_t now = millis();
    if (now - lastStatusMs >= 5000) {
        lastStatusMs = now;
        if (boot_error) {
            Serial.println(boot_error);
        } else if (!logging_ok) {
            Serial.println("[LOG] ERROR receiver stopped");
        } else if (ready && WiFi.status() != WL_CONNECTED) {
            Serial.printf("[WIFI] connecting status=%d\n", static_cast<int>(WiFi.status()));
        } else if (ready && listening) {
            Serial.printf("[UDP] listening ip=%s port=%u\n", WiFi.localIP().toString().c_str(), kDesktopPort);
        }
    }
    if (!ready || !logging_ok) { delay(100); return; }
    if (WiFi.status() != WL_CONNECTED) {
        if (listening) { udp.stop(); listening = false; }
        delay(100);
        return;
    }
    if (!listening) {
        if (!udp.begin(kDesktopPort)) {
            Serial.println("[UDP] ERROR bind");
            delay(1000);
            return;
        }
        listening = true;
        Serial.printf("[UDP] listening ip=%s port=%u\n", WiFi.localIP().toString().c_str(), kDesktopPort);
    }
    int length = udp.parsePacket();
    if (length > 0) receivePacket(length);
    else delay(1);
}

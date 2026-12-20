#include <Arduino.h>
#include <Arduino_GFX_Library.h>
#include <FS.h>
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
#include <cstring>
#include <limits>
#include <new>
#include <string>
#include <vector>

#include "comm_and_io.h"
#include "nav_core.h"
#include "state_machine.h"
#include "../hybrid_amoled/geometry.h"
#include "../hybrid_amoled/tile_cache.h"
#include "render_selection.h"
#include "../osm_single_tile.h"
#if __has_include("../navigation/imoled_config.h")
#include "../navigation/imoled_config.h"
#else
#include "../navigation/imoled_config.example.h"
#endif

HWCDC USBSerial;
#define Serial USBSerial

namespace {
using hybrid_map::CacheKey;
using hybrid_map::kHeight;
using hybrid_map::kTileSize;
using hybrid_map::kWidth;

constexpr uint32_t kNavTickMs = 250;
constexpr uint32_t kRunIdleMs = 1500;
constexpr size_t kCacheCap = 32;
constexpr size_t kMaxRenderTiles = 16;
constexpr size_t kTileBytes = kTileSize * kTileSize * sizeof(uint16_t);
constexpr size_t kFramebufferBytes = kWidth * kHeight * sizeof(uint16_t);
constexpr size_t kRequiredPsramBytes = kCacheCap * kTileBytes + kFramebufferBytes;
constexpr size_t kExpectedPsramBytes = 8U * 1024U * 1024U;
constexpr char kTaskLogPath[] = "/navigation_task_log.csv";
constexpr uint8_t kTouchAddress = 0x15;
constexpr uint8_t kDisplayAddress = 0x20;
static_assert(kCacheCap >= kMaxRenderTiles, "tile cache must hold the render set");
static_assert(core::kZoomMaxLevel - core::kZoomMinLevel == 5,
              "z(0..5) map must match zoom limits");

struct TileBuffer {
    uint16_t* pixels = nullptr;
};

struct TaskMetric {
    uint64_t total_us = 0;
    uint32_t max_us = 0;
    uint32_t count = 0;

    void add(uint32_t elapsed) {
        total_us += elapsed;
        max_us = std::max(max_us, elapsed);
        ++count;
    }
};

enum TaskIndex { TOUCH_TASK, UDP_TASK, NAV_TASK, RENDER_TASK, TASK_COUNT };
const char* const kTaskNames[TASK_COUNT] = {
    "touch_and_controls", "udp_gps_ingress", "navigation_core", "map_render"
};

core::NavigationEngine navigation;
core::NavigationStateMachine state(1.0);
hybrid_map::TileCache<kCacheCap> tileCache;
TileBuffer tileBuffers[kCacheCap];
std::vector<CacheKey> pinnedTiles;
std::vector<CacheKey> renderTiles;
std::vector<int> renderSlots;
uint16_t* framebuffer = nullptr;
Arduino_DataBus* displayBus = nullptr;
Arduino_CO5300* display = nullptr;
WiFiUDP gpsUdp;
bool udpReady = false;
bool bootFailed = false;
bool sdReady = false;
bool runActive = false;
bool runLogFailed = false;
uint32_t runId = 0;
uint32_t runStartedMs = 0;
uint32_t lastGpsMs = 0;
uint32_t lastNavMs = 0;
uint32_t lastStatusMs = 0;
uint32_t lastTouchPollMs = 0;
uint64_t simTimeMs = 0;
uint64_t gpsSequence = 0;
uint32_t rejectedGps = 0;
uint32_t uncoveredPixels = 0;
uint16_t previousTouchX = 0;
uint16_t previousTouchY = 0;
bool havePreviousTouch = false;
char commandLine[20] = {};
size_t commandLength = 0;
TaskMetric taskMetrics[TASK_COUNT];
core::UdpIngress gpsIngress(core::UdpIngressMode::RAW_GPS_FOR_CORE);
std::vector<core::GpsSample> pendingGps;

PNG* activePng = nullptr;
TileBuffer* activeTile = nullptr;
File pngFile;
bool decodedRows[kTileSize];
unsigned decodedRowCount = 0;

void reportBootError(const char* message) {
    bootFailed = true;
    Serial.printf("[BOOT] ERROR %s\n", message);
}

bool initializeDisplay() {
    Wire.begin(15, 14, 400000);
    Wire.beginTransmission(kDisplayAddress);
    Wire.write(0x03);
    Wire.write(0x00);
    if (Wire.endTransmission(true) != 0) return false;
    Wire.beginTransmission(kDisplayAddress);
    Wire.write(0x01);
    Wire.write(0xff);
    if (Wire.endTransmission(true) != 0) return false;

    displayBus = new Arduino_ESP32QSPI(12, 11, 4, 5, 6, 7);
    display = new Arduino_CO5300(
        displayBus, GFX_NOT_DEFINED, 0, false, kWidth, kHeight, 16, 0, 0, 0);
    if (!displayBus || !display || !display->begin()) return false;
    displayBus->writeCommand(0x29);
    displayBus->writeCommand(0x51);
    displayBus->write(0xff);
    display->fillScreen(BLACK);
    return true;
}

void pngDraw(PNGDRAW* draw) {
    if (!activePng || !activeTile || draw->y < 0 || draw->y >= kTileSize ||
        draw->iWidth != kTileSize) return;
    activePng->getLineAsRGB565(
        draw, activeTile->pixels + draw->y * kTileSize, PNG_RGB565_LITTLE_ENDIAN, 0);
    if (!decodedRows[draw->y]) {
        decodedRows[draw->y] = true;
        ++decodedRowCount;
    }
}

bool loadPng(const char* path, TileBuffer& tile) {
    void* memory = ps_malloc(sizeof(PNG));
    if (!memory) return false;
    PNG* png = new (memory) PNG();
    activePng = png;
    activeTile = &tile;
    memset(decodedRows, 0, sizeof(decodedRows));
    decodedRowCount = 0;
    const int result = png->open(path,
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
        ok = png->getWidth() == kTileSize && png->getHeight() == kTileSize &&
             png->decode(nullptr, 0) == PNG_SUCCESS && decodedRowCount == kTileSize;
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

bool loadTile(TileBuffer& tile, int zoom, int x, int y) {
    const int count = 1 << zoom;
    if (x < 0 || y < 0 || x >= count || y >= count) return false;
    for (const char* root : {"/map_tiles", "/tiles"}) {
        for (const char* extension : {"png", "bin"}) {
            char path[80];
            snprintf(path, sizeof(path), "%s/%d/%d/%d.%s",
                     root, zoom, x, y, extension);
            if (!SD_MMC.exists(path)) continue;
            if (extension[0] == 'p') return loadPng(path, tile);
            File source = SD_MMC.open(path, FILE_READ);
            const bool valid = source && !source.isDirectory() &&
                               source.size() == kTileBytes &&
                               source.read(reinterpret_cast<uint8_t*>(tile.pixels),
                                           kTileBytes) == kTileBytes;
            if (source) source.close();
            return valid;
        }
    }
    Serial.printf("[TILE] missing z=%d x=%d y=%d\n", zoom, x, y);
    return false;
}

bool selectRenderSet(const core::RenderSnapshot& snapshot,
                     const hybrid_map::Geometry& geometry) {
    return nav_render::select_render_tiles(
        snapshot, geometry, renderTiles, kMaxRenderTiles);
}

int acquireTile(const CacheKey& key) {
    bool hit = false;
    const int slot = tileCache.acquire(key, pinnedTiles, hit);
    if (slot < 0) {
        Serial.println("[CACHE] ERROR no unpinned cache slot");
        return -1;
    }
    if (!hit) {
        if (!loadTile(tileBuffers[slot], key.zoom, key.x, key.y)) return -1;
        tileCache.commit(static_cast<size_t>(slot));
    }
    return slot;
}

void renderFrame(const core::RenderSnapshot& snapshot) {
    const hybrid_map::Geometry geometry = hybrid_map::geometry(snapshot);
    if (!selectRenderSet(snapshot, geometry)) {
        Serial.println("[RENDER] ERROR viewport needs more than 16 tiles or invalid bounds");
        display->fillScreen(BLACK);
        uncoveredPixels = kWidth * kHeight;
        return;
    }

    pinnedTiles = renderTiles;
    renderSlots.clear();
    for (const CacheKey& key : renderTiles) renderSlots.push_back(acquireTile(key));

    int tileGrid[9];
    std::fill_n(tileGrid, 9, -1);
    for (size_t i = 0; i < renderTiles.size(); ++i) {
        const int slot = renderSlots[i];
        if (slot < 0) continue;
        const int dx = renderTiles[i].x - geometry.centerX;
        const int dy = renderTiles[i].y - geometry.centerY;
        if (dx >= -1 && dx <= 1 && dy >= -1 && dy <= 1)
            tileGrid[(dy + 1) * 3 + dx + 1] = slot;
    }

    uncoveredPixels = 0;
    const float centerX = static_cast<float>(
        (geometry.tileX - geometry.centerX) * kTileSize);
    const float centerY = static_cast<float>(
        (geometry.tileY - geometry.centerY) * kTileSize);
    const float dxX = static_cast<float>(geometry.cosine * geometry.scale);
    const float dxY = static_cast<float>(geometry.sine * geometry.scale);
    for (int y = 0; y < kHeight; ++y) {
        const float sy = static_cast<float>(y - kHeight / 2);
        const float rowX = centerX - dxY * sy;
        const float rowY = centerY + dxX * sy;
        for (int x = 0; x < kWidth; ++x) {
            const float sx = static_cast<float>(x - kWidth / 2);
            const auto pixel = hybrid_map::tilePixel(rowX + dxX * sx, rowY + dxY * sx);
            int slot = -1;
            if (pixel.dx >= -1 && pixel.dx <= 1 && pixel.dy >= -1 && pixel.dy <= 1) {
                slot = tileGrid[(pixel.dy + 1) * 3 + pixel.dx + 1];
            } else {
                for (size_t i = 0; i < renderTiles.size(); ++i) {
                    if (renderSlots[i] >= 0 &&
                        renderTiles[i].x - geometry.centerX == pixel.dx &&
                        renderTiles[i].y - geometry.centerY == pixel.dy) {
                        slot = renderSlots[i];
                        break;
                    }
                }
            }
            if (slot < 0) {
                framebuffer[y * kWidth + x] = BLACK;
                ++uncoveredPixels;
            } else {
                framebuffer[y * kWidth + x] =
                    tileBuffers[slot].pixels[pixel.offset];
            }
        }
    }

    const hybrid_map::Point rider = hybrid_map::positionOnScreen(snapshot, geometry);
    const int riderX = static_cast<int>(std::lround(rider.x));
    const int riderY = static_cast<int>(std::lround(rider.y));
    if (riderX >= -12 && riderX < kWidth + 12 &&
        riderY >= -12 && riderY < kHeight + 12) {
        for (int dy = -12; dy <= 12; ++dy) {
            for (int dx = -12; dx <= 12; ++dx) {
                const int x = riderX + dx;
                const int y = riderY + dy;
                if (x < 0 || y < 0 || x >= kWidth || y >= kHeight) continue;
                const int distanceSquared = dx * dx + dy * dy;
                if (distanceSquared <= 12 * 12)
                    framebuffer[y * kWidth + x] = WHITE;
                if (distanceSquared <= 9 * 9)
                    framebuffer[y * kWidth + x] = GREEN;
            }
        }
    }

    display->draw16bitRGBBitmap(0, 0, framebuffer, kWidth, kHeight);
}

void beginRun() {
    if (runActive) return;
    runActive = true;
    runLogFailed = false;
    ++runId;
    runStartedMs = millis();
    memset(taskMetrics, 0, sizeof(taskMetrics));
    Serial.printf("[RUN] %lu started; awaiting GPS stream\n",
                  static_cast<unsigned long>(runId));
}

void finishRun() {
    if (!runActive) return;
    const uint32_t durationMs = millis() - runStartedMs;
    const size_t freeBytes = ESP.getFreePsram();
    const size_t usedBytes = freeBytes >= kExpectedPsramBytes
        ? 0 : kExpectedPsramBytes - freeBytes;
    const double usedPct = 100.0 * static_cast<double>(usedBytes) /
                           static_cast<double>(kExpectedPsramBytes);
    File log = SD_MMC.open(kTaskLogPath, FILE_APPEND);
    if (!log) {
        Serial.printf("[LOG] ERROR cannot open %s\n", kTaskLogPath);
        runLogFailed = true;
    } else {
        if (log.size() == 0) {
            log.println("run_id,task,count,total_us,avg_us,max_us,run_ms,psram_total_bytes,psram_free_bytes,psram_used_pct_of_8mb");
        }
        for (int i = 0; i < TASK_COUNT; ++i) {
            const TaskMetric& metric = taskMetrics[i];
            const double average = metric.count
                ? static_cast<double>(metric.total_us) / metric.count : 0.0;
            log.printf("%lu,%s,%lu,%llu,%.2f,%lu,%lu,%u,%u,%.3f\n",
                static_cast<unsigned long>(runId), kTaskNames[i],
                static_cast<unsigned long>(metric.count),
                static_cast<unsigned long long>(metric.total_us), average,
                static_cast<unsigned long>(metric.max_us),
                static_cast<unsigned long>(durationMs),
                static_cast<unsigned>(ESP.getPsramSize()),
                static_cast<unsigned>(freeBytes), usedPct);
        }
        log.flush();
        if (log.getWriteError()) {
            Serial.printf("[LOG] ERROR writing %s\n", kTaskLogPath);
            runLogFailed = true;
        }
        log.close();
    }
    Serial.printf("[RUN] %lu ended duration_ms=%lu psram_used=%.3f%% log=%s\n",
        static_cast<unsigned long>(runId), static_cast<unsigned long>(durationMs),
        usedPct, runLogFailed ? "FAIL" : "PASS");
    runActive = false;
}

void acceptGpsPacket() {
    const int packetLength = gpsUdp.parsePacket();
    if (packetLength <= 0) return;
    const uint32_t started = micros();
    char buffer[2049];
    if (packetLength > 2048) {
        while (gpsUdp.available()) gpsUdp.read();
        ++rejectedGps;
        Serial.println("[UDP] ERROR GPS datagram exceeds 2048 bytes");
        if (runActive) taskMetrics[UDP_TASK].add(micros() - started);
        return;
    }
    const int received = gpsUdp.read(buffer, packetLength);
    if (received != packetLength) {
        ++rejectedGps;
        Serial.println("[UDP] ERROR incomplete GPS datagram");
        if (runActive) taskMetrics[UDP_TASK].add(micros() - started);
        return;
    }
    std::string error;
    core::UdpIngressResult result;
    if (gpsSequence >= static_cast<uint64_t>(std::numeric_limits<int>::max())) {
        Serial.println("[UDP] ERROR GPS sequence exhausted");
        return;
    }
    const double timestamp = static_cast<double>(millis()) / 1000.0;
    if (!gpsIngress.parse(std::string(buffer, received), static_cast<int>(gpsSequence + 1),
                          timestamp, result, error) || !result.gps_sample) {
        ++rejectedGps;
        Serial.printf("[UDP] REJECT GPS: %s\n", error.c_str());
        if (runActive) taskMetrics[UDP_TASK].add(micros() - started);
        return;
    }
    ++gpsSequence;
    beginRun();
    lastGpsMs = millis();
    pendingGps.push_back(*result.gps_sample);
    state.handle_event("GPS_FIX", nullptr, result.gps_sample->seq);
    if (runActive) taskMetrics[UDP_TASK].add(micros() - started);
}

bool readTouch(uint16_t& x, uint16_t& y, bool& pressed) {
    Wire.beginTransmission(kTouchAddress);
    Wire.write(0x02);
    if (Wire.endTransmission(false) != 0 ||
        Wire.requestFrom(kTouchAddress, static_cast<uint8_t>(5)) != 5) return false;
    const uint8_t points = Wire.read() & 0x0f;
    const uint8_t xh = Wire.read();
    const uint8_t xl = Wire.read();
    const uint8_t yh = Wire.read();
    const uint8_t yl = Wire.read();
    const uint16_t rawX = static_cast<uint16_t>(((xh & 0x0f) << 8) | xl);
    const uint16_t rawY = static_cast<uint16_t>(((yh & 0x0f) << 8) | yl);
    pressed = points != 0;
    if (rawX > kWidth || rawY > kHeight) {
        x = static_cast<uint16_t>(static_cast<uint32_t>(rawX) * (kWidth - 1) / 4095);
        y = static_cast<uint16_t>(static_cast<uint32_t>(rawY) * (kHeight - 1) / 4095);
    } else {
        x = rawX;
        y = rawY;
    }
    return true;
}

void pollTouchAndSerial() {
    const uint32_t started = micros();
    if (millis() - lastTouchPollMs >= 20) {
        lastTouchPollMs = millis();
        uint16_t x = 0, y = 0;
        bool pressed = false;
        if (readTouch(x, y, pressed)) {
            if (!pressed) {
                havePreviousTouch = false;
            } else if (havePreviousTouch) {
                std::vector<double> delta{
                    static_cast<double>(x) - previousTouchX,
                    static_cast<double>(y) - previousTouchY};
                if ((delta[0] != 0.0 || delta[1] != 0.0) &&
                    !state.handle_event("PAN", &delta))
                    Serial.println("[TOUCH] Pan ignored outside navigation");
            }
            if (pressed) {
                previousTouchX = x;
                previousTouchY = y;
                havePreviousTouch = true;
            }
        }
    }

    while (Serial.available()) {
        const char value = static_cast<char>(Serial.read());
        if (value == '\r' || value == '\n') {
            if (commandLength) {
                commandLine[commandLength] = '\0';
                const std::string command(commandLine);
                commandLength = 0;
                if (command == "c") {
                    if (!state.handle_event("RECENTER"))
                        Serial.println("[INPUT] c rejected outside navigation");
                    else Serial.println("[INPUT] Pan cleared");
                } else if (command == "H" || command == "N") {
                    const std::vector<double> orientation{command == "H" ? 1.0 : 0.0};
                    if (!state.handle_event("SET_MAP_ORIENTATION", &orientation))
                        Serial.println("[INPUT] Orientation rejected outside navigation");
                    else Serial.printf("[INPUT] Orientation %s\n", command == "H" ? "HU" : "NU");
                } else if (command.size() == 4 && command[0] == 'z' &&
                           command[1] == '(' && command[3] == ')') {
                    if (command[2] < '0' || command[2] > '9') {
                        Serial.println("[INPUT] Zoom command must be z(0) through z(5)");
                        continue;
                    }
                    const int index = command[2] - '0';
                    int level = core::kZoomMinLevel;
                    if (!core::zoom_level_from_test_index(index, level)) {
                        Serial.println("[INPUT] Zoom index must be in 0..5");
                        continue;
                    }
                    const std::vector<double> zoomValue{static_cast<double>(level)};
                    if (!state.handle_event("SET_ZOOM_LEVEL", &zoomValue))
                        Serial.println("[INPUT] Zoom rejected outside navigation");
                    else Serial.printf("[INPUT] z(%d) -> zoom %d\n", index, level);
                } else if (command == "q") {
                    finishRun();
                } else {
                    Serial.printf("[INPUT] Unknown command: %s\n", command.c_str());
                }
            }
        } else if (commandLength < sizeof(commandLine) - 1) {
            commandLine[commandLength++] = value;
        } else {
            commandLength = 0;
            Serial.println("[INPUT] Command too long; discarded");
        }
    }
    if (runActive) taskMetrics[TOUCH_TASK].add(micros() - started);
}

core::RenderSnapshot makeSnapshot(const core::NavSolution& solution) {
    core::RenderSnapshot snapshot;
    snapshot.state = core::system_state_name(state.state);
    snapshot.lat = solution.lat;
    snapshot.lon = solution.lon;
    snapshot.speed_kmh = solution.speed_kmh;
    snapshot.heading_deg = solution.heading_deg;
    snapshot.distance_km = solution.distance_km;
    snapshot.elev_gain_m = solution.elev_gain_m;
    snapshot.gps_status = solution.gps_status;
    snapshot.gps_lost_sec = solution.gps_lost_sec;
    snapshot.pos_uncertainty_m = solution.pos_uncertainty_m;
    snapshot.map_orientation =
        core::map_orientation_name(state.map_orientation);
    snapshot.zoom = state.zoom_level;
    snapshot.pan_active = state.pan_active;
    snapshot.pan_offset_px = state.pan_offset_px;
    snapshot.brightness_pct = state.brightness_pct;
    snapshot.rec_state = core::nav_substate_name(state.nav_substate);
    return snapshot;
}

void runNavigationTick() {
    const uint32_t started = micros();
    const uint32_t now = millis();
    uint32_t elapsed = now - lastNavMs;
    if (elapsed == 0 || elapsed > 2000) elapsed = kNavTickMs;
    lastNavMs = now;
    const double dt = static_cast<double>(elapsed) / 1000.0;
    simTimeMs += elapsed;
    state.update(dt);
    if (state.state == core::SystemState::MAIN_MENU &&
        !state.transition_to(core::SystemState::NAV_RECORDING)) {
        state.transition_to(core::SystemState::ERROR);
        Serial.println("[FSM] ERROR entering navigation");
    }

    core::NavTickInput input;
    input.dt_sec = dt;
    input.sim_time_sec = static_cast<double>(simTimeMs) / 1000.0;
    input.gps_samples.swap(pendingGps);
    input.map_orientation = state.map_orientation;
    input.zoom_level = state.zoom_level;
    input.pan_active = state.pan_active;
    input.pan_offset_px = state.pan_offset_px;
    input.viewport_width = kWidth;
    const core::NavSolution solution = navigation.step(input);
    const uint32_t navElapsed = micros() - started;
    if (runActive) taskMetrics[NAV_TASK].add(navElapsed);

    const core::RenderSnapshot snapshot = makeSnapshot(solution);
    const uint32_t renderStarted = micros();
    display->setBrightness(static_cast<uint8_t>(state.brightness_pct * 255 / 100));
    renderFrame(snapshot);
    if (runActive) taskMetrics[RENDER_TASK].add(micros() - renderStarted);
    if (uncoveredPixels)
        Serial.printf("[RENDER] uncovered_pixels=%lu\n",
                      static_cast<unsigned long>(uncoveredPixels));
}

void connectWifi() {
    if (!kWifiSsid[0] || strcmp(kWifiSsid, "YOUR_WIFI_SSID") == 0) {
        reportBootError("configure Wi-Fi in navigation/imoled_config.h");
        return;
    }
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.begin(kWifiSsid, kWifiPassword);
    Serial.println("[WIFI] connecting");
}
}  // namespace

void setup() {
    Serial.begin(115200);
    Serial.setTxTimeoutMs(0);
    Serial.println("[BOOT] Navigation core + map renderer");
    if (!initializeDisplay()) {
        reportBootError("display initialization failed");
        return;
    }

    osm_tile::OsmSingleTileRenderer sd(*display);
    sdReady = sd.beginSd();
    if (!sdReady) {
        reportBootError("SD mount failed");
        return;
    }
    if (ESP.getPsramSize() < kRequiredPsramBytes) {
        reportBootError("insufficient PSRAM for 32-tile cache and framebuffer");
        return;
    }
    framebuffer = static_cast<uint16_t*>(heap_caps_malloc(
        kFramebufferBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    for (TileBuffer& tile : tileBuffers) {
        tile.pixels = static_cast<uint16_t*>(heap_caps_malloc(
            kTileBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (!tile.pixels) {
            reportBootError("tile cache allocation failed");
            return;
        }
    }
    if (!framebuffer) {
        reportBootError("framebuffer allocation failed");
        return;
    }
    Serial.printf("[PSRAM] total=%u free=%u required=%u cache_tiles=%u\n",
        static_cast<unsigned>(ESP.getPsramSize()),
        static_cast<unsigned>(ESP.getFreePsram()),
        static_cast<unsigned>(kRequiredPsramBytes),
        static_cast<unsigned>(kCacheCap));
    connectWifi();
    lastNavMs = millis();
}

void loop() {
    if (bootFailed) {
        delay(100);
        return;
    }
    pollTouchAndSerial();
    if (WiFi.status() == WL_CONNECTED && !udpReady) {
        udpReady = gpsUdp.begin(kDesktopPort);
        if (udpReady)
            Serial.printf("[UDP] GPS listening %s:%u\n",
                WiFi.localIP().toString().c_str(), kDesktopPort);
        else
            Serial.println("[UDP] ERROR failed to bind GPS port");
    }
    if (udpReady) acceptGpsPacket();

    const uint32_t now = millis();
    if (now - lastNavMs >= kNavTickMs) runNavigationTick();
    if (runActive && static_cast<uint32_t>(now - lastGpsMs) >= kRunIdleMs)
        finishRun();
    if (now - lastStatusMs >= 5000) {
        lastStatusMs = now;
        Serial.printf("[STATUS] wifi=%d state=%s zoom=%d orientation=%s pan=%d "
                      "gps_rejected=%lu cache_hits=%llu cache_misses=%llu "
                      "evictions=%llu uncovered=%lu\n",
            WiFi.status() == WL_CONNECTED, core::system_state_name(state.state),
            state.zoom_level, core::map_orientation_name(state.map_orientation),
            state.pan_active, static_cast<unsigned long>(rejectedGps),
            static_cast<unsigned long long>(tileCache.hits),
            static_cast<unsigned long long>(tileCache.misses),
            static_cast<unsigned long long>(tileCache.evictions),
            static_cast<unsigned long>(uncoveredPixels));
    }
    delay(1);
}

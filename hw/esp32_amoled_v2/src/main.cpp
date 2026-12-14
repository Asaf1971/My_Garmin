#include <Arduino.h>
#include <Wire.h>
#include <Arduino_GFX_Library.h>
#include <HWCDC.h>
#include <SD_MMC.h>

#include "osm_single_tile.h"

HWCDC USBSerial;
#define Serial USBSerial

namespace {

constexpr int kI2cSda = 15;
constexpr int kI2cScl = 14;
constexpr uint8_t kTca9554Address = 0x20;

constexpr int kLcdCs = 12;
constexpr int kLcdSclk = 11;
constexpr int kLcdSdio0 = 4;
constexpr int kLcdSdio1 = 5;
constexpr int kLcdSdio2 = 6;
constexpr int kLcdSdio3 = 7;

Arduino_DataBus *s_bus = nullptr;
Arduino_CO5300 *s_gfx = nullptr;
osm_tile::OsmSingleTileRenderer *s_tileRenderer = nullptr;
bool s_loaded = false;
bool s_sd_ready = false;

bool wakeDisplay() {
    Wire.beginTransmission(kTca9554Address);
    Wire.write(0x03);
    Wire.write(0x00);
    if (Wire.endTransmission(true) != 0) {
        Serial.println("[DISP] ERROR: TCA9554 config-port write failed");
        return false;
    }

    delay(20);
    Wire.beginTransmission(kTca9554Address);
    Wire.write(0x01);
    Wire.write(0xFF);
    if (Wire.endTransmission(true) != 0) {
        Serial.println("[DISP] ERROR: TCA9554 output-port write failed");
        return false;
    }
    return true;
}

} // namespace

void setup() {
    Serial.begin(115200);
    Serial.setTxTimeoutMs(0);
    delay(1000);

    Serial.println("[BOOT] ESP32-S3 single OSM tile test");
    Serial.printf("[BOOT] PSRAM: %u bytes\n",
                  static_cast<unsigned>(ESP.getPsramSize()));

    Wire.begin(kI2cSda, kI2cScl, 400000);
    if (!wakeDisplay()) {
        Serial.println("[DISP] WARNING: display wake failed; continuing");
    }

    s_bus = new Arduino_ESP32QSPI(
        kLcdCs, kLcdSclk, kLcdSdio0, kLcdSdio1, kLcdSdio2, kLcdSdio3);
    s_gfx = new Arduino_CO5300(
        s_bus, GFX_NOT_DEFINED, 0, false,
        osm_tile::kDisplayWidth, osm_tile::kDisplayHeight,
        osm_tile::kCo5300ColumnOffset1,
        osm_tile::kCo5300RowOffset1,
        osm_tile::kCo5300ColumnOffset2,
        osm_tile::kCo5300RowOffset2);

    Serial.println("[DISP] Initializing CO5300...");
    if (!s_gfx->begin()) {
        Serial.println("[DISP] ERROR: gfx->begin() failed");
        return;
    }

    s_gfx->fillScreen(RED);
    s_gfx->fillRect(0, 0, 368, 448, RED);
    s_gfx->fillRect(366, 0, 2, 448, WHITE);
    s_bus->writeCommand(0x29);
    s_bus->writeCommand(0x51);
    s_bus->write(0xFF);
    Serial.println("[DISP] Diagnostic red fill complete");
    Serial.flush();
    delay(1200);

    s_gfx->fillScreen(GREEN);
    Serial.println("[DISP] Diagnostic green fill complete");
    Serial.flush();
    delay(1200);

    s_gfx->fillScreen(BLACK);
    s_gfx->setBrightness(200);
    s_gfx->fillRect(40, 40, 288, 368, BLUE);
    Serial.println("[DISP] Diagnostic blue rectangle complete");
    Serial.flush();
    Serial.println("[DISP] CO5300 initialized");

    s_tileRenderer = new osm_tile::OsmSingleTileRenderer(*s_gfx);
    if (!s_tileRenderer->beginSd()) {
        Serial.println("[MAP] ERROR: cannot load tile because SD_MMC is unavailable");
        return;
    }
    s_sd_ready = true;

    osm_tile::OsmTileConfig tile;
    tile.zoom = 12;
    tile.tile_x = 2449;
    tile.tile_y = 1651;
    tile.sd_root_path = "/map_tiles";

    s_loaded = s_tileRenderer->loadAndDisplay(tile);
    if (!s_loaded) {
        Serial.println("[MAP] ERROR: tile load/display failed");
        s_gfx->fillScreen(RED);
        s_gfx->setCursor(8, 8);
        s_gfx->setTextColor(WHITE);
        s_gfx->setTextSize(2);
        s_gfx->println("TILE NOT FOUND");
        s_gfx->printf("CHECK: /map_tiles/%u/%u/%u.png",
                      tile.zoom, tile.tile_x, tile.tile_y);
    }
}

void loop() {
    static uint32_t lastCheckMs = 0;
    const uint32_t now = millis();

    if (s_sd_ready && (now - lastCheckMs >= 2000)) {
        lastCheckMs = now;

        const char *candidatePaths[] = {
            "/map_tiles/12/2449/1651.png",
        };

        Serial.println("[LOOP] Checking zoom-12 test tile");
        for (const char *path : candidatePaths) {
            File tileFile = SD_MMC.open(path, FILE_READ);
            if (tileFile && !tileFile.isDirectory()) {
                const uint32_t size = tileFile.size();
                uint8_t signature[8] = {0};
                const size_t bytesRead = tileFile.read(signature, sizeof(signature));

                Serial.printf(
                    "[LOOP] FILE READ: name=%s size=%lu bytes read=%u signature=",
                    path, static_cast<unsigned long>(size),
                    static_cast<unsigned>(bytesRead));
                for (size_t i = 0; i < bytesRead; ++i) {
                    Serial.printf("%02X", signature[i]);
                }
                Serial.println();
                tileFile.close();
            } else {
                Serial.printf("[LOOP] FILE NOT FOUND: name=%s\n", path);
                if (tileFile) {
                    tileFile.close();
                }
            }
        }
    }

    delay(100);
}

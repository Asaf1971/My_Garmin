#pragma once

#include "comm_and_io.h"

#include <cstdio>
#include <cstring>
#include <string>

namespace nav_stats {

constexpr uint16_t rgb(uint8_t r, uint8_t g, uint8_t b) {
    return static_cast<uint16_t>(((r & 0xf8) << 8) | ((g & 0xfc) << 3) | (b >> 3));
}

template <typename Canvas>
void drawPageDots(Canvas& canvas, const std::string& page) {
    canvas.fillCircle(340, 20, 8, page == "MAP" ? 0x0620 : 0x4229);
    canvas.fillCircle(340, 44, 8, page == "STATS" ? 0x0620 : 0x4229);
}

template <typename Canvas>
void text(Canvas& canvas, int x, int y, const char* value, int size, uint16_t color) {
    canvas.setTextColor(color);
    canvas.setTextSize(size);
    canvas.setCursor(x, y);
    canvas.print(value);
}

template <typename Canvas>
void centered(Canvas& canvas, int x, int y, int width, const char* value,
              int maxSize, uint16_t color) {
    const int length = static_cast<int>(std::strlen(value));
    int size = maxSize;
    while (size > 1 && length * 6 * size > width - 12) --size;
    text(canvas, x + (width - length * 6 * size) / 2, y, value, size, color);
}

template <typename Canvas>
void card(Canvas& canvas, int x, int y, const char* label, double value,
          bool available, bool decimal, bool sign, const char* unit,
          uint16_t background, uint16_t accent) {
    constexpr int width = 162;
    canvas.fillRoundRect(x, y, width, 156, 14, background);
    canvas.drawRoundRect(x, y, width, 156, 14, rgb(70, 78, 81));
    centered(canvas, x, y + 15, width, label, 2, accent);
    char buffer[40];
    if (!available) std::snprintf(buffer, sizeof(buffer), "--");
    else {
        std::snprintf(buffer, sizeof(buffer), decimal ? "%.1f" : (sign ? "%+.0f" : "%.0f"), value);
        if (std::strlen(buffer) > 24)
            std::snprintf(buffer, sizeof(buffer), sign ? "%+.3g" : "%.3g", value);
    }
    centered(canvas, x, y + 56, width, buffer, 5, 0xffff);
    centered(canvas, x, y + 122, width, unit, 2, rgb(160, 170, 178));
}

template <typename Canvas>
void draw(Canvas& canvas, const core::RenderSnapshot& snapshot) {
    constexpr uint16_t white = 0xffff;
    constexpr uint16_t orange = rgb(255, 116, 65);
    canvas.fillScreen(0);
    canvas.drawCircle(23, 43, 6, orange);
    canvas.drawCircle(41, 43, 6, orange);
    canvas.drawLine(23, 43, 29, 32, orange);
    canvas.drawLine(29, 32, 35, 43, orange);
    canvas.drawLine(35, 43, 23, 43, orange);
    canvas.drawLine(35, 43, 41, 43, orange);
    canvas.drawLine(41, 43, 37, 31, orange);
    canvas.drawLine(28, 29, 33, 29, orange);
    text(canvas, 52, 20, "ACTIVITY STATS", 2, white);

    const uint16_t status = snapshot.rec_state == "RECORDING" ? rgb(239, 68, 68) :
        snapshot.rec_state == "PAUSED" ? rgb(234, 179, 8) : rgb(125, 140, 150);
    canvas.fillCircle(58, 60, 3, status);
    const unsigned long elapsed = static_cast<unsigned long>(snapshot.recording_elapsed_sec);
    char timer[32];
    std::snprintf(timer, sizeof(timer), "%02lu:%02lu:%02lu",
                  elapsed / 3600, (elapsed / 60) % 60, elapsed % 60);
    text(canvas, 68, 52, timer, 2, rgb(190, 202, 211));
    canvas.drawLine(16, 82, 352, 82, rgb(65, 70, 76));

    canvas.fillRoundRect(252, 14, 64, 27, 10, rgb(10, 19, 28));
    if (snapshot.clock_hhmm.size() == 5)
        text(canvas, 254, 20, snapshot.clock_hhmm.c_str(), 2, white);
    else
        centered(canvas, 252, 20, 64, snapshot.clock_hhmm.c_str(), 1, white);
    drawPageDots(canvas, "STATS");

    card(canvas, 16, 98, "DISTANCE", snapshot.distance_km, true, true, false,
         "km", rgb(13, 22, 29), rgb(126, 172, 196));
    card(canvas, 191, 98, "SPEED", snapshot.speed_kmh, true, true, false,
         "km/h", rgb(20, 19, 18), rgb(241, 190, 96));
    card(canvas, 16, 268, "ELEVATION", snapshot.elevation_m.value_or(0.0),
         snapshot.elevation_m.has_value(), false, false,
         "m", rgb(14, 31, 27), rgb(111, 201, 160));
    card(canvas, 191, 268, "ELEV. GAIN", snapshot.elev_gain_m, true, false, true,
         "m", rgb(24, 21, 21), rgb(244, 133, 95));
}

} // namespace nav_stats

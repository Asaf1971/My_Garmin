#pragma once

#include <math.h>
#include <stdint.h>

namespace five_tile {

constexpr int kTilePixels = 256;
constexpr int kScale = 2;
constexpr int kTileScreenPixels = kTilePixels * kScale;
constexpr int kWidth = 368;
constexpr int kHeight = 448;

struct Point {
    int x;
    int y;
};

struct Leg {
    const char *name;
    Point from;
    Point to;
    uint32_t durationMs;
};

constexpr Leg kLegs[] = {
    {"UP",             {0, 0},                  {0, -kTileScreenPixels}, 30000},
    {"DOWN",           {0, -kTileScreenPixels}, {0, kTileScreenPixels},  60000},
    {"RETURN_VERTICAL",{0, kTileScreenPixels},  {0, 0},                  30000},
    {"RIGHT",          {0, 0},                  {kTileScreenPixels, 0},  30000},
    {"LEFT",           {kTileScreenPixels, 0},  {-kTileScreenPixels, 0}, 60000},
    {"RETURN_HORIZONTAL", {-kTileScreenPixels, 0}, {0, 0},               30000},
};
constexpr unsigned kLegCount = sizeof(kLegs) / sizeof(kLegs[0]);
constexpr float kFinalHeadingDeg = 375.0f;

inline uint32_t totalDurationMs() {
    uint32_t total = 0;
    for (unsigned i = 0; i < kLegCount; ++i) total += kLegs[i].durationMs;
    return total;
}

inline float headingDegrees(unsigned legIndex, uint32_t elapsedMs) {
    uint32_t elapsed = 0;
    for (unsigned i = 0; i < legIndex && i < kLegCount; ++i) {
        elapsed += kLegs[i].durationMs;
    }
    if (legIndex < kLegCount) {
        elapsed += elapsedMs < kLegs[legIndex].durationMs ?
            elapsedMs : kLegs[legIndex].durationMs;
    }
    return kFinalHeadingDeg * elapsed / totalDurationMs();
}

inline float normalizedHeadingDegrees(float heading) {
    const float normalized = fmodf(heading, 360.0f);
    return normalized < 0.0f ? normalized + 360.0f : normalized;
}

struct Rotation {
    float cosine;
    float sine;
};

inline Rotation rotationForHeading(float heading) {
    const float radians = normalizedHeadingDegrees(heading) * (3.14159265358979323846f / 180.0f);
    return {cosf(radians), sinf(radians)};
}

// Inverse-map screen pixels into the north-up tile coordinates.
inline Point worldPosition(int x, int y, Point offset, Rotation rotation) {
    const float screenX = static_cast<float>(x - kWidth / 2);
    const float screenY = static_cast<float>(y - kHeight / 2);
    return {
        static_cast<int>(floorf(rotation.cosine * screenX - rotation.sine * screenY)) +
            kTileScreenPixels / 2 + offset.x,
        static_cast<int>(floorf(rotation.sine * screenX + rotation.cosine * screenY)) +
            kTileScreenPixels / 2 + offset.y,
    };
}

inline Point position(const Leg &leg, uint32_t elapsedMs) {
    if (elapsedMs >= leg.durationMs) return leg.to;
    return {
        leg.from.x + static_cast<int>(
            static_cast<int64_t>(leg.to.x - leg.from.x) * elapsedMs / leg.durationMs),
        leg.from.y + static_cast<int>(
            static_cast<int64_t>(leg.to.y - leg.from.y) * elapsedMs / leg.durationMs),
    };
}

// Coordinates relative to the center tile, in scaled screen pixels.
inline int tileOffset(int coordinate) {
    if (coordinate < 0) return -1 - (-(coordinate + 1) / kTileScreenPixels);
    return coordinate / kTileScreenPixels;
}

inline int tilePixel(int coordinate, int tileOffsetValue) {
    return (coordinate - tileOffsetValue * kTileScreenPixels) / kScale;
}

} // namespace five_tile

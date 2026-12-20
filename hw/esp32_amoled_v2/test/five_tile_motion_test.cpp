#include "../src/Tests/five_tile_motion.h"

#include <cassert>
#include <cstdio>

using namespace five_tile;

static void checkAxis(int length, int offset, bool moving) {
    for (int p = 0; p < length; ++p) {
        const int world = p - length / 2 + kTileScreenPixels / 2 + offset;
        const int tile = tileOffset(world);
        const int pixel = tilePixel(world, tile);
        assert(tile >= -1 && tile <= 1);
        assert(pixel >= 0 && pixel < kTilePixels);
        if (!moving) assert(tile == 0);
    }
}

int main() {
    const Point targets[] = {
        {0, -512}, {0, 512}, {0, 0}, {512, 0}, {-512, 0}, {0, 0},
    };
    const uint32_t durations[] = {30000, 60000, 30000, 30000, 60000, 30000};
    uint32_t total = 0;
    Point previous = {0, 0};
    assert(kLegCount == 6);
    for (unsigned i = 0; i < kLegCount; ++i) {
        const Leg &leg = kLegs[i];
        assert(leg.from.x == previous.x && leg.from.y == previous.y);
        assert(leg.to.x == targets[i].x && leg.to.y == targets[i].y);
        assert(leg.durationMs == durations[i]);
        const Point start = position(leg, 0);
        const Point middle = position(leg, leg.durationMs / 2);
        const Point end = position(leg, leg.durationMs);
        const Point late = position(leg, leg.durationMs + 1);
        assert(start.x == leg.from.x && start.y == leg.from.y);
        assert(middle.x == (leg.from.x + leg.to.x) / 2);
        assert(middle.y == (leg.from.y + leg.to.y) / 2);
        assert(end.x == leg.to.x && end.y == leg.to.y);
        assert(late.x == end.x && late.y == end.y);
        previous = end;
        total += leg.durationMs;
    }
    assert(total == 240000);

    // The stationary axis stays inside the center column/row for every pixel.
    // Therefore no diagonal tile is needed at any integer motion offset.
    for (int offset = -kTileScreenPixels; offset <= kTileScreenPixels; ++offset) {
        checkAxis(kWidth, offset, true);
        checkAxis(kHeight, 0, false);
        checkAxis(kWidth, 0, false);
        checkAxis(kHeight, offset, true);
    }
    assert(tileOffset(-1) == -1 && tilePixel(-1, -1) == 255);
    assert(tileOffset(0) == 0 && tilePixel(0, 0) == 0);
    assert(tileOffset(511) == 0 && tilePixel(511, 0) == 255);
    assert(tileOffset(512) == 1 && tilePixel(512, 1) == 0);
    assert(tileOffset(-513) == -2 && tilePixel(-513, -2) == 255);
    assert(tileOffset(1024) == 2 && tilePixel(1024, 2) == 0);

    assert(totalDurationMs() == total);
    assert(headingDegrees(0, 0) == 0.0f);
    for (unsigned i = 0; i + 1 < kLegCount; ++i) {
        assert(headingDegrees(i, kLegs[i].durationMs) == headingDegrees(i + 1, 0));
        assert(headingDegrees(i, kLegs[i].durationMs + 1) == headingDegrees(i + 1, 0));
    }
    assert(headingDegrees(kLegCount - 1, kLegs[kLegCount - 1].durationMs) == 375.0f);
    assert(normalizedHeadingDegrees(360.0f) == 0.0f);
    assert(normalizedHeadingDegrees(375.0f) == 15.0f);
    assert(normalizedHeadingDegrees(-15.0f) == 345.0f);
    const uint32_t wrapMs = total * 360 / 375;
    assert(headingDegrees(kLegCount - 1, wrapMs - (total - kLegs[kLegCount - 1].durationMs)) == 360.0f);

    const Point center = {0, 0};
    const Rotation north = rotationForHeading(0.0f);
    const Rotation east = rotationForHeading(90.0f);
    const Point northAbove = worldPosition(kWidth / 2, kHeight / 2 - 100, center, north);
    const Point eastAbove = worldPosition(kWidth / 2, kHeight / 2 - 100, center, east);
    assert(northAbove.x == 256 && northAbove.y == 156);
    assert(eastAbove.x == 356 && eastAbove.y >= 255 && eastAbove.y <= 256);
    const Point wrapped = worldPosition(10, 20, center, rotationForHeading(360.0f));
    const Point unrotated = worldPosition(10, 20, center, north);
    assert(wrapped.x == unrotated.x && wrapped.y == unrotated.y);

    unsigned gaps = 0;
    const Rotation diagonal = rotationForHeading(45.0f);
    for (int y = 0; y < kHeight; ++y) {
        for (int x = 0; x < kWidth; ++x) {
            const Point world = worldPosition(x, y, {512, 0}, diagonal);
            const int dx = tileOffset(world.x);
            const int dy = tileOffset(world.y);
            if (dx < -1 || dx > 1 || dy < -1 || dy > 1 || (dx != 0 && dy != 0)) {
                ++gaps;
            }
        }
    }
    assert(gaps > 0 && gaps < static_cast<unsigned>(kWidth * kHeight));
    std::puts("five-tile motion and viewport tests passed");
}

#include "../src/navigation_render/battery_status.h"

#include <cassert>

int main() {
    using namespace battery_status;
    Reading low = decode(0x4a, 0x08, 0x40, 19);
    assert(low.status == Status::OK && low.percent == 19 && !low.charger_connected);
    assert(lowPower(false, low));
    Reading boundary = decode(0x4a, 0x08, 0x40, 20);
    assert(!lowPower(false, boundary) && lowPower(true, boundary));
    Reading plugged = decode(0x4a, 0x28, 0x20, 34);
    assert(plugged.charger_connected && plugged.charging && lowPower(true, plugged));
    plugged.percent = 35;
    assert(!lowPower(true, plugged));
    Reading invalid = decode(0x4a, 0x28, 0, 101);
    assert(invalid.status == Status::INVALID_PERCENT && invalid.charger_connected);
    assert(lowPower(true, invalid) && !lowPower(false, invalid));
    Reading absent = decode(0x4a, 0x20, 0, 0);
    assert(absent.status == Status::NO_BATTERY && absent.charger_connected);
    Reading badId = decode(0, 0x28, 0, 50);
    assert(badId.status == Status::WRONG_CHIP && !badId.charger_known);
    Reading ioError;
    assert(ioError.status == Status::IO_ERROR && lowPower(true, ioError));
    assert(!decode(0x4a, 0x28, 0x08, 50).charger_connected);
}

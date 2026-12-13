#pragma once

namespace drivers {

enum class InitStatus {
    NotImplemented,
};

struct PeripheralStatus {
    InitStatus display;
    InitStatus touch;
    InitStatus rtc;
};

PeripheralStatus initialize();

}  // namespace drivers

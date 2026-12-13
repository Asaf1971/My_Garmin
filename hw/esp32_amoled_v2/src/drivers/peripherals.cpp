#include "peripherals.h"

namespace drivers {
namespace {

InitStatus initializeDisplay() {
    return InitStatus::NotImplemented;
}

InitStatus initializeTouch() {
    return InitStatus::NotImplemented;
}

InitStatus initializeRtc() {
    return InitStatus::NotImplemented;
}

}  // namespace

PeripheralStatus initialize() {
    return {initializeDisplay(), initializeTouch(), initializeRtc()};
}

}  // namespace drivers

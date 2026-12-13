#include "bringup.h"

#include <Arduino.h>

#include "comm/serial_status.h"
#include "drivers/peripherals.h"

namespace bringup {
namespace {

constexpr unsigned long kReportIntervalMs = 5000;
drivers::PeripheralStatus peripheralStatus;
unsigned long lastReportMs = 0;

}  // namespace

void setup() {
    serial_status::begin();
    peripheralStatus = drivers::initialize();
    serial_status::report(peripheralStatus);
    lastReportMs = millis();
}

void loop() {
    const unsigned long now = millis();
    if (now - lastReportMs >= kReportIntervalMs) {
        serial_status::report(peripheralStatus);
        lastReportMs = now;
    }
    delay(10);
}

}  // namespace bringup

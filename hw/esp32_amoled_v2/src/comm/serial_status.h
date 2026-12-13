#pragma once

#include "drivers/peripherals.h"

namespace serial_status {

void begin();
void report(const drivers::PeripheralStatus& status);

}  // namespace serial_status

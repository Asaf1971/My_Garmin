#include "serial_status.h"

#include <Arduino.h>

namespace serial_status {
namespace {

const char* statusText(drivers::InitStatus status) {
    switch (status) {
        case drivers::InitStatus::NotImplemented:
            return "not implemented";
    }
    return "unknown status";
}

}  // namespace

void begin() {
    Serial.begin(115200);
}

void report(const drivers::PeripheralStatus& status) {
    Serial.println("\nESP32-S3 AMOLED V2 bring-up skeleton");
    Serial.printf("PSRAM: %s (%lu bytes)\n",
                  psramFound() ? "detected" : "not detected",
                  static_cast<unsigned long>(ESP.getPsramSize()));
    Serial.printf("CO5300 display: %s\n", statusText(status.display));
    Serial.printf("CST820 touch: %s\n", statusText(status.touch));
    Serial.printf("PCF85063 RTC: %s\n", statusText(status.rtc));
}

}  // namespace serial_status

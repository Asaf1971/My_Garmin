#include <Arduino.h>

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("=== ESP32-S3 AMOLED Smoke Test Started ===");
}

void loop() {
  static uint32_t tick = 0;
  Serial.printf("Smoke alive | tick=%lu | freeHeap=%u | psram=%u\n",
                static_cast<unsigned long>(tick++),
                static_cast<unsigned int>(ESP.getFreeHeap()),
                static_cast<unsigned int>(ESP.getPsramSize()));
  delay(2000);
}
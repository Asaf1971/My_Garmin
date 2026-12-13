#include <Arduino.h>
#include <Wire.h>

constexpr uint8_t PCF85063_ADDR = 0x51;
constexpr uint8_t CST820_ADDR   = 0x15;

struct I2CPinPair {
  int sda;
  int scl;
  const char* label;
};

constexpr I2CPinPair CANDIDATE_I2C[] = {
  {15, 14, "Waveshare AMOLED (SDA=15, SCL=14)"},
  {47, 48, "ESP32-S3 Alt-1 (SDA=47, SCL=48)"},
  {8,  9,  "ESP32-S3 Alt-2 (SDA=8, SCL=9)"},
  {6,  7,  "ESP32-S3 Alt-3 (SDA=6, SCL=7)"}
};

int activeSda = -1;
int activeScl = -1;
const char* activeLabel = "none";

bool probeI2CDevice(uint8_t addr) {
  Wire.beginTransmission(addr);
  return (Wire.endTransmission() == 0);
}

bool readPCF85063Seconds(uint8_t &secBcd) {
  Wire.beginTransmission(PCF85063_ADDR);
  Wire.write(0x04);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(PCF85063_ADDR, static_cast<uint8_t>(1)) != 1) return false;
  secBcd = Wire.read();
  return true;
}

bool readCST820ChipId(uint8_t &chipId) {
  Wire.beginTransmission(CST820_ADDR);
  Wire.write(0xA7);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(CST820_ADDR, static_cast<uint8_t>(1)) != 1) return false;
  chipId = Wire.read();
  return true;
}

bool readCST820Touch(uint8_t &points, uint16_t &x, uint16_t &y) {
  Wire.beginTransmission(CST820_ADDR);
  Wire.write(0x02);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(CST820_ADDR, static_cast<uint8_t>(5)) != 5) return false;
  points = Wire.read() & 0x0F;
  uint8_t xh = Wire.read();
  uint8_t xl = Wire.read();
  uint8_t yh = Wire.read();
  uint8_t yl = Wire.read();
  x = ((xh & 0x0F) << 8) | xl;
  y = ((yh & 0x0F) << 8) | yl;
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(1500);

  Serial.println("\n=== ESP32-S3 AMOLED V2 Smoke Test ===");

  size_t psramSize = ESP.getPsramSize();
  Serial.printf("[PSRAM] %s (%u bytes)\n",
                psramSize > 0 ? "PASS" : "FAIL",
                static_cast<unsigned int>(psramSize));

  bool busFound = false;
  for (const auto& pair : CANDIDATE_I2C) {
    Wire.end();
    Wire.begin(pair.sda, pair.scl, 100000);
    delay(20);

    bool hasRtc   = probeI2CDevice(PCF85063_ADDR);
    bool hasTouch = probeI2CDevice(CST820_ADDR);

    if (hasRtc || hasTouch) {
      busFound = true;
      activeSda = pair.sda;
      activeScl = pair.scl;
      activeLabel = pair.label;
      Serial.printf("[I2C]   PASS - %s\n", pair.label);

      if (hasRtc) {
        uint8_t secReg = 0;
        if (readPCF85063Seconds(secReg)) {
          uint8_t sec = ((secReg >> 4) & 0x07) * 10 + (secReg & 0x0F);
          Serial.printf("[RTC]   PASS - PCF85063 (0x51), sec=%02u\n", sec);
        } else {
          Serial.println("[RTC]   WARN - PCF85063 at 0x51, register read failed");
        }
      } else {
        Serial.println("[RTC]   FAIL - PCF85063 (0x51) not detected");
      }

      if (hasTouch) {
        uint8_t chipId = 0;
        if (readCST820ChipId(chipId)) {
          Serial.printf("[TOUCH] PASS - CST820 (0x15), ChipID=0x%02X\n", chipId);
        } else {
          Serial.println("[TOUCH] WARN - CST820 at 0x15 detected (try touching screen)");
        }
      } else {
        Serial.println("[TOUCH] FAIL - CST820 (0x15) not detected");
      }
      break;
    }
  }

  if (!busFound) {
    Serial.println("[I2C]   FAIL - No I2C device found on candidate pins");
  }

  Serial.println("[DISP]  PENDING - CO5300 display check");
}

void loop() {
  uint8_t pts = 0;
  uint16_t x = 0, y = 0;
  if (readCST820Touch(pts, x, y) && pts > 0) {
    Serial.printf("[TOUCH] points=%u | x=%u | y=%u\n", pts, x, y);
    delay(150);
  }

  static uint32_t lastPrint = 0;
  if (millis() - lastPrint >= 3000) {
    lastPrint = millis();
    uint8_t secReg = 0;
    uint8_t sec = readPCF85063Seconds(secReg)
                      ? (((secReg >> 4) & 0x07) * 10 + (secReg & 0x0F))
                      : 99;
    Serial.printf("[HEARTBEAT] I2C=(SDA=%d,SCL=%d) | uptime=%lus | RTC sec=%02u\n",
                  activeSda, activeScl, millis() / 1000, sec);
  }
}
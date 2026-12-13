#include <Arduino.h>
#include <Wire.h>
#include <Arduino_GFX_Library.h>

constexpr int I2C_SDA = 15;
constexpr int I2C_SCL = 14;
constexpr uint8_t ADDR_TCA9554  = 0x20;
constexpr uint8_t ADDR_CST820   = 0x15;
constexpr uint8_t ADDR_PCF85063 = 0x51;

// רגיסטרים ב-PCF85063
constexpr uint8_t REG_CTRL1   = 0x00;
constexpr uint8_t REG_SECONDS = 0x04;
constexpr uint8_t REG_MINUTES = 0x05;
constexpr uint8_t REG_HOURS   = 0x06;

// רגיסטר נקודות מגע ב-CST820 (0x02: מספר נקודות, 0x03..0x06: Xh, Xl, Yh, Yl)
constexpr uint8_t REG_TOUCH_FINGERS = 0x02;

constexpr int LCD_CS     = 12;
constexpr int LCD_SCLK   = 11;
constexpr int LCD_SDIO0  = 4;
constexpr int LCD_SDIO1  = 5;
constexpr int LCD_SDIO2  = 6;
constexpr int LCD_SDIO3  = 7;
constexpr int LCD_WIDTH  = 368;
constexpr int LCD_HEIGHT = 448;

Arduino_DataBus *bus = new Arduino_ESP32QSPI(
    LCD_CS, LCD_SCLK, LCD_SDIO0, LCD_SDIO1, LCD_SDIO2, LCD_SDIO3);

Arduino_GFX *gfx = new Arduino_CO5300(
    bus, GFX_NOT_DEFINED, 0,
    false,
    LCD_WIDTH, LCD_HEIGHT,
    16, 0, 0, 0);

enum ScreenMode {
  MODE_CLOCK,
  MODE_KEYPAD
};

struct RtcClock {
  uint8_t hour;
  uint8_t minute;
  uint8_t second;
  bool ok;
};

struct TouchPoint {
  bool pressed;
  int x;
  int y;
};

static ScreenMode screenMode = MODE_CLOCK;
static char digitsBuf[7] = "";   // עד 6 ספרות: HHMMSS
static size_t digitsLen = 0;
static char keypadMsg[36] = "ENTER HHMMSS";
static char clockNote[36] = "TAP CLOCK TO SET";

static uint8_t decToBcd(uint8_t v) {
  return (uint8_t)(((v / 10U) << 4) | (v % 10U));
}

static uint8_t bcdToDec(uint8_t v) {
  return (uint8_t)(((v >> 4) * 10U) + (v & 0x0FU));
}

static bool i2cWriteByte(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission(true) == 0);
}

static bool i2cReadBytes(uint8_t addr, uint8_t reg, uint8_t *out, size_t len) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(true) != 0) {
    return false;
  }
  delayMicroseconds(50);
  size_t got = Wire.requestFrom((int)addr, (int)len, (int)true);
  if (got != len) {
    return false;
  }
  for (size_t i = 0; i < len; i++) {
    out[i] = Wire.read();
  }
  return true;
}

static bool wakeDisplay() {
  if (!i2cWriteByte(ADDR_TCA9554, 0x03, 0x00)) return false;
  delay(20);
  return i2cWriteByte(ADDR_TCA9554, 0x01, 0xFF);
}

static bool rtcSetHMS(uint8_t hh, uint8_t mm, uint8_t ss) {
  if (hh > 23 || mm > 59 || ss > 59) return false;

  uint8_t ctrl1 = 0;
  if (i2cReadBytes(ADDR_PCF85063, REG_CTRL1, &ctrl1, 1)) {
    ctrl1 &= ~(1U << 5);
    i2cWriteByte(ADDR_PCF85063, REG_CTRL1, ctrl1);
  }

  Wire.beginTransmission(ADDR_PCF85063);
  Wire.write(REG_SECONDS);
  Wire.write((uint8_t)(decToBcd(ss) & 0x7FU));
  Wire.write((uint8_t)(decToBcd(mm) & 0x7FU));
  Wire.write((uint8_t)(decToBcd(hh) & 0x3FU));
  return (Wire.endTransmission(true) == 0);
}

static RtcClock rtcReadHMS() {
  RtcClock c{0, 0, 0, false};
  uint8_t raw[3] = {0, 0, 0};
  if (!i2cReadBytes(ADDR_PCF85063, REG_SECONDS, raw, 3)) {
    return c;
  }
  c.second = bcdToDec((uint8_t)(raw[0] & 0x7FU));
  c.minute = bcdToDec((uint8_t)(raw[1] & 0x7FU));
  c.hour   = bcdToDec((uint8_t)(raw[2] & 0x3FU));
  c.ok     = (c.hour <= 23 && c.minute <= 59 && c.second <= 59);
  return c;
}

static TouchPoint readTouchCST820() {
  TouchPoint tp{false, -1, -1};
  uint8_t fingers = 0;
  if (!i2cReadBytes(ADDR_CST820, REG_TOUCH_FINGERS, &fingers, 1)) {
    return tp;
  }
  if ((fingers & 0x0F) == 0) {
    return tp;
  }
  uint8_t xy[4] = {0};
  if (!i2cReadBytes(ADDR_CST820, 0x03, xy, 4)) {
    return tp;
  }
  int x = ((xy[0] & 0x0F) << 8) | xy[1];
  int y = ((xy[2] & 0x0F) << 8) | xy[3];
  if (x >= 0 && x < LCD_WIDTH && y >= 0 && y < LCD_HEIGHT) {
    tp.pressed = true;
    tp.x = x;
    tp.y = y;
  }
  return tp;
}

static void formatDigitsPreview(char *out, size_t outLen) {
  char padded[7] = {'-', '-', '-', '-', '-', '-', '\0'};
  for (size_t i = 0; i < digitsLen && i < 6; i++) {
    padded[i] = digitsBuf[i];
  }
  snprintf(out, outLen, "%c%c:%c%c:%c%c",
           padded[0], padded[1], padded[2], padded[3], padded[4], padded[5]);
}

static void drawClockScreen(const RtcClock &c) {
  gfx->fillScreen(BLACK);

  gfx->setTextColor(CYAN);
  gfx->setTextSize(2);
  gfx->setCursor(20, 28);
  gfx->print("PCF85063 RTC + TOUCH");

  // אזור לחיצה על השעון לפתיחת התפריט
  gfx->drawRoundRect(16, 105, 336, 110, 12, DARKGREY);

  char buf[16];
  snprintf(buf, sizeof(buf), "%02u:%02u:%02u", c.hour, c.minute, c.second);

  gfx->setTextColor(c.ok ? GREEN : RED);
  gfx->setTextSize(5);
  gfx->setCursor(28, 136);
  gfx->print(c.ok ? buf : "--:--:--");

  gfx->setTextColor(YELLOW);
  gfx->setTextSize(2);
  gfx->setCursor(20, 250);
  gfx->print(clockNote);
}

// פריסת מקשים פשוטה על 368x448:
// שורת תצוגה למעלה (y: 20..88), 3 עמודות (רוחב 104 כל אחת, מרווח 8):
// x: 16..120 | 128..232 | 240..344
// שורות כפתורים:
// y: 105..170 -> 1, 2, 3
// y: 178..243 -> 4, 5, 6
// y: 251..316 -> 7, 8, 9
// y: 324..389 -> CLR, 0, ENTER
static void drawKeypadScreen() {
  gfx->fillScreen(BLACK);

  char preview[16];
  formatDigitsPreview(preview, sizeof(preview));

  gfx->fillRoundRect(16, 16, 336, 72, 10, NAVY);
  gfx->setTextColor(WHITE);
  gfx->setTextSize(4);
  gfx->setCursor(68, 34);
  gfx->print(preview);

  const char *labels[4][3] = {
      {"1", "2", "3"},
      {"4", "5", "6"},
      {"7", "8", "9"},
      {"CLR", "0", "OK"}
  };

  constexpr int colX[3] = {16, 128, 240};
  constexpr int rowY[4] = {104, 177, 250, 323};
  constexpr int btnW = 104;
  constexpr int btnH = 65;

  for (int r = 0; r < 4; r++) {
    for (int c = 0; c < 3; c++) {
      uint16_t fill = DARKGREY;
      if (r == 3 && c == 0) fill = MAROON;
      if (r == 3 && c == 2) fill = DARKGREEN;

      gfx->fillRoundRect(colX[c], rowY[r], btnW, btnH, 8, fill);
      gfx->drawRoundRect(colX[c], rowY[r], btnW, btnH, 8, WHITE);

      gfx->setTextColor(WHITE);
      gfx->setTextSize(r == 3 ? 2 : 3);
      int tx = colX[c] + ((r == 3 && c == 0) ? 32 : ((r == 3 && c == 2) ? 38 : 42));
      int ty = rowY[r] + ((r == 3) ? 24 : 20);
      gfx->setCursor(tx, ty);
      gfx->print(labels[r][c]);
    }
  }

  gfx->setTextColor(YELLOW);
  gfx->setTextSize(2);
  gfx->setCursor(16, 404);
  gfx->print(keypadMsg);
}

static bool applyEnteredDigits() {
  if (digitsLen != 6) {
    snprintf(keypadMsg, sizeof(keypadMsg), "NEED 6 DIGITS (HHMMSS)");
    return false;
  }
  int hh = (digitsBuf[0] - '0') * 10 + (digitsBuf[1] - '0');
  int mm = (digitsBuf[2] - '0') * 10 + (digitsBuf[3] - '0');
  int ss = (digitsBuf[4] - '0') * 10 + (digitsBuf[5] - '0');

  if (hh > 23 || mm > 59 || ss > 59) {
    snprintf(keypadMsg, sizeof(keypadMsg), "INVALID TIME RANGE");
    return false;
  }

  if (!rtcSetHMS((uint8_t)hh, (uint8_t)mm, (uint8_t)ss)) {
    snprintf(keypadMsg, sizeof(keypadMsg), "RTC WRITE ERROR");
    return false;
  }

  snprintf(clockNote, sizeof(clockNote), "SET %02d:%02d:%02d OK", hh, mm, ss);
  Serial.printf("[RTC] Set via keypad: %02d:%02d:%02d\n", hh, mm, ss);
  digitsLen = 0;
  digitsBuf[0] = '\0';
  return true;
}

static void handleTouch(const TouchPoint &tp) {
  if (screenMode == MODE_CLOCK) {
    // לחיצה על אזור השעון פותחת את לוח המקשים
    if (tp.x >= 16 && tp.x <= 352 && tp.y >= 100 && tp.y <= 230) {
      screenMode = MODE_KEYPAD;
      digitsLen = 0;
      digitsBuf[0] = '\0';
      snprintf(keypadMsg, sizeof(keypadMsg), "ENTER HHMMSS");
      drawKeypadScreen();
    }
    return;
  }

  // מצב לוח מקשים
  constexpr int colX[3] = {16, 128, 240};
  constexpr int rowY[4] = {104, 177, 250, 323};
  constexpr int btnW = 104;
  constexpr int btnH = 65;

  for (int r = 0; r < 4; r++) {
    for (int c = 0; c < 3; c++) {
      if (tp.x >= colX[c] && tp.x <= colX[c] + btnW &&
          tp.y >= rowY[r] && tp.y <= rowY[r] + btnH) {
        if (r == 3 && c == 0) {
          // CLR: אם יש ספרות — מוחק; אם ריק — חוזר לשעון
          if (digitsLen > 0) {
            digitsLen = 0;
            digitsBuf[0] = '\0';
            snprintf(keypadMsg, sizeof(keypadMsg), "CLEARED");
            drawKeypadScreen();
          } else {
            screenMode = MODE_CLOCK;
            drawClockScreen(rtcReadHMS());
          }
          return;
        }
        if (r == 3 && c == 2) {
          // ENTER / OK
          if (applyEnteredDigits()) {
            screenMode = MODE_CLOCK;
            drawClockScreen(rtcReadHMS());
          } else {
            drawKeypadScreen();
          }
          return;
        }

        const char *numStr = nullptr;
        if (r < 3) {
          static const char grid[3][3] = {
              {'1', '2', '3'},
              {'4', '5', '6'},
              {'7', '8', '9'}
          };
          static char single[2] = {0, 0};
          single[0] = grid[r][c];
          numStr = single;
        } else if (r == 3 && c == 1) {
          numStr = "0";
        }

        if (numStr && digitsLen < 6) {
          digitsBuf[digitsLen++] = numStr[0];
          digitsBuf[digitsLen] = '\0';
          snprintf(keypadMsg, sizeof(keypadMsg), "DIGITS: %u/6", (unsigned)digitsLen);
          drawKeypadScreen();
        }
        return;
      }
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);

  Wire.begin(I2C_SDA, I2C_SCL, 100000);
  wakeDisplay();
  delay(50);

  gfx->begin();
  gfx->fillScreen(BLACK);

  RtcClock initClock = rtcReadHMS();
  if (!initClock.ok) {
    snprintf(clockNote, sizeof(clockNote), "TAP CLOCK TO SET TIME");
  }
  drawClockScreen(initClock);
  Serial.println("READY (RTC + CST820 TOUCH)");
}

void loop() {
  static uint32_t lastTouchMs = 0;
  static uint32_t lastRtcMs = 0;
  static int lastSec = -1;

  uint32_t nowMs = millis();

  if (nowMs - lastTouchMs >= 160) {
    TouchPoint tp = readTouchCST820();
    if (tp.pressed) {
      lastTouchMs = nowMs;
      handleTouch(tp);
    }
  }

  if (screenMode == MODE_CLOCK && (nowMs - lastRtcMs >= 300)) {
    lastRtcMs = nowMs;
    RtcClock c = rtcReadHMS();
    if (c.ok && (int)c.second != lastSec) {
      lastSec = (int)c.second;
      Serial.printf("[RTC] %02u:%02u:%02u\n", c.hour, c.minute, c.second);
      drawClockScreen(c);
    }
  }
}
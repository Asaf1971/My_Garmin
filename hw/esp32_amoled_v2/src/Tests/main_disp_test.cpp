#include <Arduino.h>
#include <Wire.h>
#include <Arduino_GFX_Library.h>

constexpr int I2C_SDA = 15;
constexpr int I2C_SCL = 14;
constexpr uint8_t ADDR_TCA9554 = 0x20;

constexpr int LCD_CS     = 12;
constexpr int LCD_SCLK   = 11;
constexpr int LCD_SDIO0  = 4;
constexpr int LCD_SDIO1  = 5;
constexpr int LCD_SDIO2  = 6;
constexpr int LCD_SDIO3  = 7;
constexpr int LCD_WIDTH  = 368;
constexpr int LCD_HEIGHT = 448;

constexpr uint16_t COLORS[] = {BLACK, RED, GREEN, BLUE, WHITE};
constexpr const char *COLOR_NAMES[] = {"BLACK", "RED", "GREEN", "BLUE", "WHITE"};
constexpr size_t NUM_COLORS = 5;

Arduino_DataBus *bus = new Arduino_ESP32QSPI(
    LCD_CS, LCD_SCLK, LCD_SDIO0, LCD_SDIO1, LCD_SDIO2, LCD_SDIO3);

Arduino_GFX *gfx = new Arduino_CO5300(
    bus, GFX_NOT_DEFINED, 0,
    false,
    LCD_WIDTH, LCD_HEIGHT,
    16, 0, 0, 0);

bool wakeDisplay() {
  Wire.beginTransmission(ADDR_TCA9554);
  Wire.write(0x03);
  Wire.write(0x00);
  if (Wire.endTransmission() != 0) return false;
  delay(20);
  Wire.beginTransmission(ADDR_TCA9554);
  Wire.write(0x01);
  Wire.write(0xFF);
  return (Wire.endTransmission() == 0);
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Wire.begin(I2C_SDA, I2C_SCL, 400000);
  wakeDisplay();
  delay(50);
  gfx->begin();
  bus->writeCommand(0x29);
  delay(20);
  bus->writeCommand(0x51);
  bus->write(0xFF);
  
  // ניקוי חד-פעמי של ה-GRAM הפנימי לשחור כולל שוליים מעבר ל-368x448
  gfx->fillRect(0, 0, 384, 460, BLACK);
  delay(20);

  Serial.println("READY");
}

void loop() {
  static size_t i = 0;
  gfx->fillScreen(COLORS[i]);

  // מלבן מלא עם קואורדינטות ומידות זוגיות
  uint16_t boxCol = (COLORS[i] == WHITE) ? BLACK : WHITE;
  gfx->fillRect(40, 40, 120, 120, boxCol);
// פס בדיקה אנכי בקצה הימני של רוחב 368
  gfx->fillRect(366, 0, 2, LCD_HEIGHT, WHITE);

  // בדיקה נקודתית: האם עמודות 368..371 מגיבות לכתיבה ישירה ל-GRAM
  uint16_t testCol = 0x0000; // שחור (נסה 0xF800 לאדום אם תרצה לראות בבירור)
  uint8_t hi = (testCol >> 8) & 0xFF;
  uint8_t lo = testCol & 0xFF;

  // CASET (0x2A): עמודות 368 עד 371
  bus->writeCommand(0x2A);
  bus->write(0x01); bus->write(0x70); // 368 = 0x0170
  bus->write(0x01); bus->write(0x73); // 371 = 0x0173

  // RASET (0x2B): שורות 0 עד 447
  bus->writeCommand(0x2B);
  bus->write(0x00); bus->write(0x00);
  bus->write(0x01); bus->write(0xBF); // 447 = 0x01BF

  // RAMWR (0x2C): כתיבת פיקסלים לכל השורות
  bus->writeCommand(0x2C);
  for (int y = 0; y < LCD_HEIGHT; y++) {
    for (int x = 0; x < 4; x++) {
      bus->write(hi);
      bus->write(lo);
    }
  }

  Serial.printf("COLOR=%s\n", COLOR_NAMES[i]);
  i = (i + 1) % NUM_COLORS;
  delay(2000);
}

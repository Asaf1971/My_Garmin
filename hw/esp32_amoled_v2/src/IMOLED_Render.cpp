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

constexpr int SCREEN_W = 368;
constexpr int SCREEN_H = 448;

Arduino_DataBus *bus = new Arduino_ESP32QSPI(
    LCD_CS, LCD_SCLK, LCD_SDIO0, LCD_SDIO1, LCD_SDIO2, LCD_SDIO3);

Arduino_GFX *gfx = new Arduino_CO5300(
    bus, GFX_NOT_DEFINED, 0,
    false,
    SCREEN_W, SCREEN_H,
    16, 0, 0, 0);

static Arduino_Canvas *s_canvas = nullptr;
static bool s_canvas_drawn = false;

static int s_state = 0;
static uint32_t s_last_tick = 0;

static bool wakeDisplay() {
  Wire.beginTransmission(ADDR_TCA9554);
  Wire.write(0x03);
  Wire.write(0x00);
  if (Wire.endTransmission(true) != 0) return false;
  delay(20);
  Wire.beginTransmission(ADDR_TCA9554);
  Wire.write(0x01);
  Wire.write(0xFF);
  return (Wire.endTransmission(true) == 0);
}

static void drawSimpleCanvasOnce() {
  if (s_canvas_drawn) return;
  s_canvas_drawn = true;

  s_canvas = new Arduino_Canvas(SCREEN_W, SCREEN_H, gfx, 0, 0, 0);
  if (s_canvas == nullptr) {
    Serial.println("[CANVAS] alloc failed");
    Serial.flush();
    return;
  }

  if (!s_canvas->begin()) {
    Serial.println("[CANVAS] begin() failed");
    Serial.flush();
    delete s_canvas;
    s_canvas = nullptr;
    return;
  }

  s_canvas->fillScreen(BLACK);
  s_canvas->fillRect(20, 40, 120, 60, RED);
  s_canvas->fillRect(160, 40, 120, 60, GREEN);
  s_canvas->setCursor(20, 112);
  s_canvas->setTextSize(1);
  s_canvas->setTextColor(WHITE);
  s_canvas->print("CANVAS GFX OK");
  s_canvas->flush();

  Serial.println("[CANVAS] flush() done");
  Serial.flush();
}

void setup() {
  Serial.begin(115200);
  delay(300);
  s_state = 1;
}

void loop() {
  uint32_t now = millis();
  if (now - s_last_tick >= 1000) {
    s_last_tick = now;
    Serial.printf("[t=%lu] state=%d host=%d\n",
                  (unsigned long)now, s_state, (int)ESP32QSPI_SPI_HOST);
    Serial.flush();
  }

  if (s_state == 1) {
    Wire.begin(I2C_SDA, I2C_SCL, 100000);
    bool w = wakeDisplay();
    Serial.printf("[t=%lu] wake=%d\n", (unsigned long)millis(), w ? 1 : 0);
    Serial.flush();
    s_state = 2;
  } else if (s_state == 2) {
    s_state = 3;
    gfx->begin();
    s_state = 4;
  } else if (s_state == 4 && !s_canvas_drawn) {
    drawSimpleCanvasOnce();
  }
}
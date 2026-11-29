#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>

// Пины из схемы
#define TFT_CS    10
#define TFT_MOSI  11
#define TFT_SCK   12
#define TFT_DC    13
#define TFT_RST   14

// Аппаратный SPI2 (FSPI), MISO у дисплея нет → -1
Adafruit_ST7735 tft(&SPI, TFT_CS, TFT_DC, TFT_RST);

void setup() {
  Serial.begin(115200);

  SPI.begin(TFT_SCK, -1, TFT_MOSI, TFT_CS);

  // Для 1.44" обычно подходит GREENTAB; если картинка смещена
  // или цвета странные — попробуйте INITR_144GREENTAB → INITR_BLACKTAB
  tft.initR(INITR_144GREENTAB);
  tft.setSPISpeed(20000000);      // 20 МГц; при хороших проводах можно 40 МГц
  tft.setRotation(0);
  tft.fillScreen(ST77XX_BLACK);

  // Цветные полосы
  const uint16_t colors[] = {
    ST77XX_RED, ST77XX_ORANGE, ST77XX_YELLOW,
    ST77XX_GREEN, ST77XX_CYAN, ST77XX_BLUE, ST77XX_MAGENTA
  };
  for (int i = 0; i < 7; i++) {
    tft.fillRect(0, i * 8, tft.width(), 8, colors[i]);
  }

  tft.setTextWrap(false);
  tft.setTextColor(ST77XX_WHITE);
  tft.setTextSize(2);
  tft.setCursor(8, 66);
  tft.print("ESP32-S3");

  tft.setTextSize(1);
  tft.setCursor(8, 88);
  tft.print("ST7735 128x128");
}

void loop() {
  // Счётчик секунд; фон задан вторым аргументом — без стирания и мерцания
  static uint32_t last = 0;
  if (millis() - last >= 1000) {
    last = millis();
    tft.setTextSize(2);
    tft.setTextColor(ST77XX_YELLOW, ST77XX_BLACK);
    tft.setCursor(8, 104);
    tft.printf("%5lu s", millis() / 1000);
  }
}
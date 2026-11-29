#include <Arduino_GFX_Library.h>

// Пины дисплея для Waveshare ESP32-S3-LCD-1.47B
#define LCD_MOSI 45
#define LCD_SCLK 40
#define LCD_CS   42
#define LCD_DC   41
#define LCD_RST  39
#define LCD_BL   46

Arduino_DataBus *bus = new Arduino_ESP32SPI(
  LCD_DC, LCD_CS, LCD_SCLK, LCD_MOSI, GFX_NOT_DEFINED
);

Arduino_GFX *gfx = new Arduino_ST7789(
  bus, LCD_RST, 0 /* rotation */, true /* IPS */,
  172 /* width */, 320 /* height */,
  34 /* col_offset1 */, 0 /* row_offset1 */,
  34 /* col_offset2 */, 0 /* row_offset2 */
);

void setup() {
  Serial.begin(115200);

  // Включаем подсветку на GPIO 46 (ревизия 1.47B)
  pinMode(LCD_BL, OUTPUT);
  digitalWrite(LCD_BL, HIGH);

  if (!gfx->begin()) {
    Serial.println("Ошибка инициализации дисплея!");
    while (true) {
      delay(100);
    }
  }

  gfx->fillScreen(RGB565_BLACK);

  gfx->setTextSize(2);
  gfx->setTextColor(RGB565_WHITE, RGB565_BLACK);
  gfx->setCursor(10, 16);
  gfx->println("ESP32-S3");
  gfx->setCursor(10, 40);
  gfx->println("LCD 1.47B");

  gfx->fillRect(10, 75, 152, 24, RGB565_RED);
  gfx->fillRect(10, 105, 152, 24, RGB565_GREEN);
  gfx->fillRect(10, 135, 152, 24, RGB565_BLUE);

  gfx->drawRect(10, 170, 152, 60, RGB565_YELLOW);
  gfx->setTextSize(1);
  gfx->setTextColor(RGB565_YELLOW, RGB565_BLACK);
  gfx->setCursor(18, 195);
  gfx->println("Display Test OK");

  Serial.println("Тест экрана запущен успешно.");
}

void loop() {
  static uint32_t counter = 0;

  gfx->setTextSize(2);
  gfx->setTextColor(RGB565_CYAN, RGB565_BLACK);
  gfx->setCursor(10, 250);
  gfx->print("Tick: ");
  gfx->print(counter++);
  gfx->print("   ");

  delay(500);
}
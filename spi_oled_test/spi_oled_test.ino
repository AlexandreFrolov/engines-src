#include <SPI.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <Adafruit_SSD1306.h>

// ---------- TFT 1.44" (SPI) ----------
#define TFT_CS    10
#define TFT_MOSI  11
#define TFT_SCK   12
#define TFT_DC    13
#define TFT_RST   14
//#define TFT_TAB   INITR_BLACKTAB   // если картинка смещена: INITR_144GREENTAB
#define TFT_TAB   INITR_144GREENTAB

Adafruit_ST7735 tft(&SPI, TFT_CS, TFT_DC, TFT_RST);

// ---------- OLED SSD1306 128x64 (I2C) ----------
#define OLED_SDA   8
#define OLED_SCL   9
#define OLED_ADDR  0x3C

Adafruit_SSD1306 oled(128, 64, &Wire, -1);

bool oledOk = false;

void scanI2C() {
  Serial.println("Скан I2C...");
  int found = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  найдено устройство: 0x%02X\n", addr);
      found++;
    }
  }
  if (!found) Serial.println("  устройств нет — проверьте SDA/SCL и питание");
}

// Проверяет, отвечает ли устройство с заданным адресом на шине I2C.
// Нужна потому, что Adafruit_SSD1306::begin() наличие дисплея не проверяет:
// она возвращает false только при нехватке памяти под буфер кадра.
bool i2cDevicePresent(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

void drawTftStatic() {
  tft.fillScreen(ST77XX_BLACK);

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

void setup() {
  Serial.begin(115200);
  delay(500);

  // --- TFT ---
  SPI.begin(TFT_SCK, -1, TFT_MOSI, -1);
  tft.initR(TFT_TAB);
  tft.setRotation(0);
  drawTftStatic();
  Serial.println("TFT: init выполнен");

  // --- OLED ---
  Wire.begin(OLED_SDA, OLED_SCL);
  Wire.setClock(400000);          // 400 кГц
  scanI2C();

  // Сначала проверяем, откликается ли дисплей на шине I2C,
  // и только потом инициализируем драйвер.
  if (!i2cDevicePresent(OLED_ADDR)) {
    Serial.println("OLED: не найден по адресу 0x3C (попробуйте 0x3D)");
  } else if (!oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    // Здесь false означает нехватку памяти под буфер кадра
    Serial.println("OLED: не удалось выделить память под буфер");
  } else {
    oledOk = true;
    oled.clearDisplay();
    oled.setTextColor(SSD1306_WHITE);
    oled.setTextSize(2);
    oled.setCursor(0, 0);
    oled.println("ESP32-S3");
    oled.setTextSize(1);
    oled.println("SSD1306 128x64");
    oled.display();
    Serial.println("OLED: init выполнен");
  }
}

void loop() {
  static uint32_t last = 0;
  if (millis() - last < 1000) return;
  last = millis();

  uint32_t sec = millis() / 1000;

  // TFT: счётчик, фон задан — без стирания и мерцания
  tft.setTextSize(2);
  tft.setTextColor(ST77XX_YELLOW, ST77XX_BLACK);
  tft.setCursor(8, 104);
  tft.printf("%5lu s", sec);

  // OLED: аптайм и бегущая полоса
  if (oledOk) {
    oled.fillRect(0, 24, 128, 40, SSD1306_BLACK);   // стираем нижнюю часть

    oled.setTextSize(1);
    oled.setCursor(0, 28);
    oled.printf("Uptime: %lu s", sec);

    int x = (sec * 8) % 120;                        // позиция «бегунка»
    oled.drawRect(0, 46, 128, 10, SSD1306_WHITE);
    oled.fillRect(2 + x, 48, 8, 6, SSD1306_WHITE);

    oled.display();
  }
}
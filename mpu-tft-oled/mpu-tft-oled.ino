#include <SPI.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <Adafruit_SSD1306.h>

// ---------- Пины ----------
#define SDA_PIN   8
#define SCL_PIN   9
#define INT_PIN   18

#define TFT_CS    10
#define TFT_MOSI  11
#define TFT_SCK   12
#define TFT_DC    13
#define TFT_RST   14
#define TFT_TAB   INITR_144GREENTAB   // если картинка смещена: INITR_BLACKTAB

#define OLED_ADDR 0x3C
#define MPU       0x68
#define AK        0x0C

// ---------- Настройки вывода ----------
#define SERIAL_PLOT 1   // 1 = слать данные в Serial Plotter, 0 = ничего не слать
//#define PLOT_MODE   0   // 0 = акселерометр, 1 = гироскоп, 2 = магнитометр, 3 = всё
#define PLOT_MODE   3   // 0 = акселерометр, 1 = гироскоп, 2 = магнитометр, 3 = всё
#define DEBUG_INFO  0   // 1 = сообщения при старте (в Plotter лучше 0)

// Коэффициенты для выбранных диапазонов
const float ACC_SENS = 8192.0f;   // ±4 g     -> LSB/g
const float GYR_SENS = 65.5f;     // ±500 °/с -> LSB/(°/с)
const float MAG_SENS = 0.15f;     // 16 бит   -> мкТл/LSB

// График на TFT
#define GR_W        128
#define GR_H        64
#define GR_CY       32            // нулевая линия
#define GR_PX_PER_G 16            // масштаб: ±2 g на всю высоту
#define COL_GRAY    0x4208

Adafruit_ST7735  tft(&SPI, TFT_CS, TFT_DC, TFT_RST);
Adafruit_SSD1306 oled(128, 64, &Wire, -1);
bool oledOk = false;

volatile bool dataReady = false;
float asa[3] = {1, 1, 1};

// Текущие данные
float ax, ay, az, gx, gy, gz, tC;
float mx = 0, my = 0, mz = 0;
float axf = 0, ayf = 0, azf = 1;  // сглаженный акселерометр для углов и пузырька

void IRAM_ATTR onMpuInt() { dataReady = true; }

// ---------- I²C ----------
void wr(uint8_t a, uint8_t r, uint8_t v) {
  Wire.beginTransmission(a);
  Wire.write(r);
  Wire.write(v);
  Wire.endTransmission();
}

bool rd(uint8_t a, uint8_t r, uint8_t *b, uint8_t n) {
  Wire.beginTransmission(a);
  Wire.write(r);
  if (Wire.endTransmission(false)) return false;
  if (Wire.requestFrom(a, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) b[i] = Wire.read();
  return true;
}

// ---------- MPU ----------
bool initMag() {
  uint8_t id;
  if (!rd(AK, 0x00, &id, 1) || id != 0x48) return false;

  wr(AK, 0x0A, 0x00); delay(10);
  wr(AK, 0x0A, 0x0F); delay(10);                 // Fuse ROM
  uint8_t c[3];
  rd(AK, 0x10, c, 3);
  for (int i = 0; i < 3; i++) asa[i] = (c[i] - 128) / 256.0f + 1.0f;
  wr(AK, 0x0A, 0x00); delay(10);
  wr(AK, 0x0A, 0x16);                            // 16 бит, непрерывный 100 Гц
  delay(10);
  return true;
}

void initMpu() {
  wr(MPU, 0x6B, 0x80); delay(100);   // сброс
  wr(MPU, 0x6B, 0x01); delay(100);   // выход из сна, PLL

#if DEBUG_INFO
  uint8_t id = 0;
  rd(MPU, 0x75, &id, 1);
  Serial.printf("WHO_AM_I = 0x%02X\n", id);
#endif

  wr(MPU, 0x1B, 0x08);   // гироскоп ±500 °/с
  wr(MPU, 0x1C, 0x08);   // акселерометр ±4 g
  wr(MPU, 0x1A, 0x03);   // ФНЧ гироскопа 41 Гц
  wr(MPU, 0x1D, 0x03);   // ФНЧ акселерометра 44,8 Гц
  wr(MPU, 0x19, 9);      // 100 Гц
  wr(MPU, 0x37, 0x32);   // bypass + защёлка INT + сброс флага любым чтением

  bool magOk = initMag();
#if DEBUG_INFO
  Serial.println(magOk ? "AK8963 найден" : "AK8963 не отвечает");
#endif
  (void)magOk;

  // Сначала прерывание, потом разрешение Data Ready
  pinMode(INT_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(INT_PIN), onMpuInt, RISING);
  wr(MPU, 0x38, 0x01);

  uint8_t dummy;
  rd(MPU, 0x3A, &dummy, 1);
  dataReady = true;
}

bool readSensors() {
  uint8_t b[14];
  if (!rd(MPU, 0x3B, b, 14)) return false;

  auto s16 = [&](int i) { return (int16_t)((b[i] << 8) | b[i + 1]); };
  ax = s16(0) / ACC_SENS;  ay = s16(2)  / ACC_SENS;  az = s16(4)  / ACC_SENS;
  tC = s16(6) / 333.87f + 21.0f;
  gx = s16(8) / GYR_SENS;  gy = s16(10) / GYR_SENS;  gz = s16(12) / GYR_SENS;

  uint8_t st;
  if (rd(AK, 0x02, &st, 1) && (st & 0x01)) {
    uint8_t m[7];
    if (rd(AK, 0x03, m, 7) && !(m[6] & 0x08)) {
      mx = (int16_t)((m[1] << 8) | m[0]) * MAG_SENS * asa[0];
      my = (int16_t)((m[3] << 8) | m[2]) * MAG_SENS * asa[1];
      mz = (int16_t)((m[5] << 8) | m[4]) * MAG_SENS * asa[2];
    }
  }

  // Сглаживание для углов и пузырька
  axf += 0.1f * (ax - axf);
  ayf += 0.1f * (ay - ayf);
  azf += 0.1f * (az - azf);
  return true;
}

// ---------- TFT ----------
void tftStatic() {
  tft.fillScreen(ST77XX_BLACK);
  tft.drawFastHLine(0, GR_H + 1, 128, COL_GRAY);
  tft.setTextWrap(false);
  tft.setTextSize(1);
}

int gToY(float g) {
  return constrain(GR_CY - (int)(g * GR_PX_PER_G), 0, GR_H - 1);
}

void eraseColumn(int x) {
  tft.drawFastVLine(x, 0, GR_H, ST77XX_BLACK);
  tft.drawPixel(x, GR_CY, COL_GRAY);                 // 0 g
  tft.drawPixel(x, GR_CY - GR_PX_PER_G, COL_GRAY);   // +1 g
  tft.drawPixel(x, GR_CY + GR_PX_PER_G, COL_GRAY);   // -1 g
}

// График акселерометра: бегущая развёртка, перерисовывается только текущий столбец
void tftPlot() {
  static int x = 0;
  static int prevY[3];
  const uint16_t col[3] = {ST77XX_RED, ST77XX_GREEN, ST77XX_CYAN};
  const float v[3] = {ax, ay, az};

  eraseColumn(x);
  eraseColumn((x + 1) % GR_W);   // зазор перед линией

  for (int i = 0; i < 3; i++) {
    int y = gToY(v[i]);
    if (x == 0) tft.drawPixel(x, y, col[i]);
    else        tft.drawLine(x - 1, prevY[i], x, y, col[i]);
    prevY[i] = y;
  }
  x = (x + 1) % GR_W;
}

void tftValues(unsigned fs) {
  tft.setTextSize(1);

  tft.setTextColor(ST77XX_RED, ST77XX_BLACK);
  tft.setCursor(0, 69);   tft.printf("Ax%6.2f", ax);
  tft.setTextColor(ST77XX_GREEN, ST77XX_BLACK);
  tft.setCursor(0, 79);   tft.printf("Ay%6.2f", ay);
  tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
  tft.setCursor(0, 89);   tft.printf("Az%6.2f", az);

  tft.setTextColor(ST77XX_YELLOW, ST77XX_BLACK);
  tft.setCursor(68, 69);  tft.printf("Gx%6.1f", gx);
  tft.setCursor(68, 79);  tft.printf("Gy%6.1f", gy);
  tft.setCursor(68, 89);  tft.printf("Gz%6.1f", gz);

  tft.setTextColor(ST77XX_MAGENTA, ST77XX_BLACK);
  tft.setCursor(0, 101);  tft.printf("M %4.0f %4.0f %4.0f uT", mx, my, mz);

  tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
  tft.setCursor(0, 113);  tft.printf("T%5.1fC  Fs%3u Hz", tC, fs);
}

// ---------- OLED: углы и электронный уровень ----------
void oledDraw() {
  float roll  = atan2f(ayf, azf) * RAD_TO_DEG;
  float pitch = atan2f(-axf, sqrtf(ayf * ayf + azf * azf)) * RAD_TO_DEG;

  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);

  oled.setTextSize(1);
  oled.setCursor(0, 0);   oled.print("Roll, deg");
  oled.setTextSize(2);
  oled.setCursor(0, 9);   oled.printf("%+4.0f", roll);

  oled.setTextSize(1);
  oled.setCursor(0, 29);  oled.print("Pitch, deg");
  oled.setTextSize(2);
  oled.setCursor(0, 38);  oled.printf("%+4.0f", pitch);

  oled.setTextSize(1);
  oled.setCursor(0, 56);  oled.printf("T %.1f C", tC);

  // Электронный уровень
  const int cx = 96, cy = 32, R = 30;
  oled.drawCircle(cx, cy, R, SSD1306_WHITE);
  oled.drawCircle(cx, cy, 6, SSD1306_WHITE);
  oled.drawFastHLine(cx - R, cy, 2 * R + 1, SSD1306_WHITE);
  oled.drawFastVLine(cx, cy - R, 2 * R + 1, SSD1306_WHITE);

  float dx = axf * 60.0f;          // 60 px на 1 g, полный круг примерно при 30°
  float dy = -ayf * 60.0f;
  float d = sqrtf(dx * dx + dy * dy);
  if (d > R - 5) { dx *= (R - 5) / d; dy *= (R - 5) / d; }
  oled.fillCircle(cx + (int)dx, cy + (int)dy, 4, SSD1306_WHITE);

  oled.display();
}

void setup() {
  Serial.begin(115200);
  delay(500);

  // TFT
  SPI.begin(TFT_SCK, -1, TFT_MOSI, -1);
  tft.initR(TFT_TAB);
  tft.setRotation(0);
  tftStatic();

  // I²C: общая шина для MPU и OLED
  Wire.begin(SDA_PIN, SCL_PIN, 400000);

  oledOk = oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR, true, false);   // Wire уже запущен
#if DEBUG_INFO
  Serial.println(oledOk ? "OLED: ok" : "OLED: не найден по 0x3C (попробуйте 0x3D)");
#endif
  if (oledOk) { oled.clearDisplay(); oled.display(); }

  initMpu();
}

void loop() {
  static uint32_t last = 0, tPlot = 0, tTxt = 0, tOled = 0, tRate = 0;
  static unsigned cnt = 0, fs = 0;

  uint32_t now = millis();

  // Резервный опрос, если INT не пришёл за 50 мс
  if (!dataReady && now - last > 50) dataReady = true;

  if (dataReady) {
    dataReady = false;
    last = now;
    if (readSensors()) {
      cnt++;

#if SERIAL_PLOT
  #if PLOT_MODE == 0
      Serial.printf("Ax:%.3f,Ay:%.3f,Az:%.3f\n", ax, ay, az);
  #elif PLOT_MODE == 1
      Serial.printf("Gx:%.2f,Gy:%.2f,Gz:%.2f\n", gx, gy, gz);
  #elif PLOT_MODE == 2
      Serial.printf("Mx:%.2f,My:%.2f,Mz:%.2f\n", mx, my, mz);
  #else
      Serial.printf("Ax:%.3f,Ay:%.3f,Az:%.3f,Gx:%.2f,Gy:%.2f,Gz:%.2f,Mx:%.2f,My:%.2f,Mz:%.2f\n",
                    ax, ay, az, gx, gy, gz, mx, my, mz);
  #endif
#endif
    }
  }

  if (now - tRate >= 1000) { tRate = now; fs = cnt; cnt = 0; }

  if (now - tPlot >= 40)  { tPlot = now; tftPlot(); }        // график 25 Гц
  if (now - tTxt  >= 200) { tTxt  = now; tftValues(fs); }    // цифры 5 Гц
  if (oledOk && now - tOled >= 100) { tOled = now; oledDraw(); }  // OLED 10 Гц
}
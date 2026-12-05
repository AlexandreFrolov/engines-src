/*
 * MPU-92/65 (MPU-9250 + AK8963) на ESP32-S3: TFT ST7735 + OLED SSD1306.
 *
 * Что добавлено по сравнению с исходным скетчем:
 *   1. Калибровка магнитометра (hard iron + soft iron) загружается из flash (NVS).
 *      Она должна быть сохранена скетчем-калибратором (пространство имён "magcal", ключ "cal").
 *      Если калибровки нет, используются сырые значения, а на экранах появляется метка RAW.
 *   2. Курс (heading) с компенсацией наклона: по акселерометру и откалиброванному магнитометру.
 *   3. Смещение нуля гироскопа измеряется при включении (плату держать неподвижно ~2 с)
 *      и вычитается из всех показаний гироскопа.
 *
 * Курс отсчитывается от оси X датчика по часовой стрелке от магнитного севера (0..360).
 * Магнитное склонение не учитывается.
 */

#include <SPI.h>
#include <Wire.h>
#include <Preferences.h>
#include <math.h>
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
#define PLOT_MODE   3   // 0 = акселерометр, 1 = гироскоп, 2 = магнитометр сырой + калиброванный,
                        // 3 = всё, 4 = |B| до/после калибровки и курс
#define DEBUG_INFO  1   // 1 = сообщения при старте (в Plotter лучше 0)

// Коэффициенты для выбранных диапазонов
const float ACC_SENS = 8192.0f;   // ±4 g     -> LSB/g
const float GYR_SENS = 65.5f;     // ±500 °/с -> LSB/(°/с)
const float MAG_SENS = 0.15f;     // 16 бит   -> мкТл/LSB

// Оси магнитометра AK8963 относительно акселерометра и гироскопа MPU-9250:
// mag X = accel Y, mag Y = accel X, mag Z = -accel Z.
// Если курс вращается в обратную сторону или "не туда", поправьте индексы и знаки здесь.
const int8_t MAG_IDX[3] = { 1, 0, 2 };
const float  MAG_SGN[3] = { 1.0f, 1.0f, -1.0f };

// Определение смещения гироскопа при старте
const int   GYRO_CAL_SAMPLES = 200;
const float GYRO_STILL_DPS   = 1.0f;   // если разброс больше, считаем, что плату двигали, и повторяем

// График на TFT
#define GR_W        128
#define GR_H        64
#define GR_CY       32            // нулевая линия
#define GR_PX_PER_G 16            // масштаб: ±2 g на всю высоту
#define COL_GRAY    0x4208
#define COL_ORNG    0xFD20

Adafruit_ST7735  tft(&SPI, TFT_CS, TFT_DC, TFT_RST);
Adafruit_SSD1306 oled(128, 64, &Wire, -1);
bool oledOk = false;

// ---------- Калибровка магнитометра (формат как в скетче-калибраторе) ----------
struct MagCal {
  uint32_t magic;       // MAG_MAGIC, если калибровка действительна
  float c[3];           // hard iron: смещение, мкТл
  float M[3][3];        // soft iron: матрица 3x3
};
static const uint32_t MAG_MAGIC = 0x4D414731;

Preferences prefs;
MagCal cal;

static inline bool calValid(const MagCal &k) { return k.magic == MAG_MAGIC; }

static void calIdentity(MagCal &k) {
  k.magic = 0;
  for (int i = 0; i < 3; i++) {
    k.c[i] = 0;
    for (int j = 0; j < 3; j++) k.M[i][j] = (i == j) ? 1.0f : 0.0f;
  }
}

// m_cal = M * (m_raw - c)
static inline void calApply(const MagCal &k, const float in[3], float out[3]) {
  float d0 = in[0] - k.c[0], d1 = in[1] - k.c[1], d2 = in[2] - k.c[2];
  out[0] = k.M[0][0] * d0 + k.M[0][1] * d1 + k.M[0][2] * d2;
  out[1] = k.M[1][0] * d0 + k.M[1][1] * d1 + k.M[1][2] * d2;
  out[2] = k.M[2][0] * d0 + k.M[2][1] * d1 + k.M[2][2] * d2;
}

void loadCal() {
  calIdentity(cal);
  prefs.begin("magcal", false);
  if (prefs.getBytesLength("cal") == sizeof(MagCal)) {
    MagCal tmp;
    prefs.getBytes("cal", &tmp, sizeof(tmp));
    if (calValid(tmp)) cal = tmp;
  }
  prefs.end();
}

// ---------- Данные ----------
volatile bool dataReady = false;
float asa[3] = {1, 1, 1};

float ax, ay, az, gx, gy, gz, tC;
float mx = 0, my = 0, mz = 0;          // магнитометр, сырые значения, мкТл
float mcx = 0, mcy = 0, mcz = 0;       // магнитометр после калибровки (в осях магнитометра)
float rawB = 0, calB = 0;              // |B| до и после калибровки
float heading = 0;                     // курс, градусы
float axf = 0, ayf = 0, azf = 1;       // сглаженный акселерометр для углов, пузырька и курса
float gyroBias[3] = {0, 0, 0};         // смещение нуля гироскопа, °/с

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
  Serial.printf("ASA: %.3f %.3f %.3f\n", asa[0], asa[1], asa[2]);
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

// ---------- Курс с компенсацией наклона ----------
static inline void cross3(const float a[3], const float b[3], float out[3]) {
  out[0] = a[1] * b[2] - a[2] * b[1];
  out[1] = a[2] * b[0] - a[0] * b[2];
  out[2] = a[0] * b[1] - a[1] * b[0];
}

// Метод через векторные произведения (такой же, как в библиотеке Pololu для LSM303):
// E = m x a (восток), N = a x E (север), курс = угол оси X датчика от севера.
void updateHeading() {
  const float mc[3] = { mcx, mcy, mcz };
  float m[3];                              // вектор поля в осях акселерометра
  for (int i = 0; i < 3; i++) m[i] = MAG_SGN[i] * mc[MAG_IDX[i]];
  const float a[3] = { axf, ayf, azf };
  float E[3], N[3];
  cross3(m, a, E);
  cross3(a, E, N);
  float h = atan2f(E[0], N[0]) * RAD_TO_DEG;
  if (h < 0) h += 360.0f;
  heading = h;
}

// ---------- Чтение датчиков ----------
bool readSensors() {
  uint8_t b[14];
  if (!rd(MPU, 0x3B, b, 14)) return false;

  auto s16 = [&](int i) { return (int16_t)((b[i] << 8) | b[i + 1]); };
  ax = s16(0) / ACC_SENS;  ay = s16(2)  / ACC_SENS;  az = s16(4)  / ACC_SENS;
  tC = s16(6) / 333.87f + 21.0f;
  gx = s16(8) / GYR_SENS - gyroBias[0];
  gy = s16(10) / GYR_SENS - gyroBias[1];
  gz = s16(12) / GYR_SENS - gyroBias[2];

  uint8_t st;
  if (rd(AK, 0x02, &st, 1) && (st & 0x01)) {
    uint8_t m[7];
    if (rd(AK, 0x03, m, 7) && !(m[6] & 0x08)) {
      mx = (int16_t)((m[1] << 8) | m[0]) * MAG_SENS * asa[0];
      my = (int16_t)((m[3] << 8) | m[2]) * MAG_SENS * asa[1];
      mz = (int16_t)((m[5] << 8) | m[4]) * MAG_SENS * asa[2];

      float raw[3] = { mx, my, mz };
      float out[3];
      calApply(cal, raw, out);             // без калибровки это единичная матрица и нулевое смещение
      mcx = out[0]; mcy = out[1]; mcz = out[2];
      rawB = sqrtf(mx * mx + my * my + mz * mz);
      calB = sqrtf(mcx * mcx + mcy * mcy + mcz * mcz);
    }
  }

  // Сглаживание для углов, пузырька и курса
  axf += 0.1f * (ax - axf);
  ayf += 0.1f * (ay - ayf);
  azf += 0.1f * (az - azf);

  updateHeading();
  return true;
}

// ---------- Смещение нуля гироскопа ----------
bool readGyroRaw(float g[3]) {
  uint8_t b[6];
  if (!rd(MPU, 0x43, b, 6)) return false;
  g[0] = (int16_t)((b[0] << 8) | b[1]) / GYR_SENS;
  g[1] = (int16_t)((b[2] << 8) | b[3]) / GYR_SENS;
  g[2] = (int16_t)((b[4] << 8) | b[5]) / GYR_SENS;
  return true;
}

void showMessage(const char *l1, const char *l2) {
  tft.fillScreen(ST77XX_BLACK);
  tft.setTextWrap(false);
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_YELLOW, ST77XX_BLACK);
  tft.setCursor(0, 40);  tft.print(l1);
  tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
  tft.setCursor(0, 56);  tft.print(l2);

  if (oledOk) {
    oled.clearDisplay();
    oled.setTextSize(1);
    oled.setTextColor(SSD1306_WHITE);
    oled.setCursor(0, 16);  oled.print(l1);
    oled.setCursor(0, 32);  oled.print(l2);
    oled.display();
  }
}

// Плата должна неподвижно лежать, пока считается смещение нуля
void calibrateGyro() {
  delay(300);   // даём фильтрам гироскопа установиться
  for (int attempt = 0; attempt < 3; attempt++) {
    showMessage("Hold still...", "gyro offset");

    double s[3] = {0, 0, 0}, s2[3] = {0, 0, 0};
    int got = 0;
    for (int i = 0; i < GYRO_CAL_SAMPLES; i++) {
      float g[3];
      if (readGyroRaw(g)) {
        for (int k = 0; k < 3; k++) { s[k] += g[k]; s2[k] += (double)g[k] * g[k]; }
        got++;
      }
      delay(10);
    }
    if (got < GYRO_CAL_SAMPLES / 2) continue;

    float mean[3], sd[3];
    bool still = true;
    for (int k = 0; k < 3; k++) {
      mean[k] = s[k] / got;
      double var = s2[k] / got - (double)mean[k] * mean[k];
      sd[k] = var > 0 ? sqrt(var) : 0;
      if (sd[k] > GYRO_STILL_DPS) still = false;
    }
    for (int k = 0; k < 3; k++) gyroBias[k] = mean[k];

#if DEBUG_INFO
    Serial.printf("Gyro bias: %.3f %.3f %.3f dps (sd %.3f %.3f %.3f)%s\n",
                  mean[0], mean[1], mean[2], sd[0], sd[1], sd[2], still ? "" : "  - плату двигали!");
#endif
    if (still) return;
    showMessage("Moved!", "retrying...");
    delay(1000);
  }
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

  // |B| (откалиброванный, если калибровка есть) и курс
  tft.setTextColor(calValid(cal) ? ST77XX_MAGENTA : COL_ORNG, ST77XX_BLACK);
  tft.setCursor(0, 101);  tft.printf("B%6.1fuT H%4.0f ", calB, heading);

  tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
  tft.setCursor(0, 113);  tft.printf("T%5.1fC Fs%3u %s", tC, fs, calValid(cal) ? "CAL" : "RAW");
}

// ---------- OLED: углы, курс и электронный уровень ----------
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
  oled.setCursor(0, 56);  oled.printf("Hdg %3.0f%s", heading, calValid(cal) ? "" : "*");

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

  loadCal();
#if DEBUG_INFO
  if (calValid(cal)) {
    Serial.printf("Калибровка магнитометра загружена: c = %.2f %.2f %.2f uT\n", cal.c[0], cal.c[1], cal.c[2]);
  } else {
    Serial.println("Калибровки магнитометра нет в flash: работаем с сырыми значениями (RAW)");
  }
#endif

  initMpu();
  calibrateGyro();     // плата неподвижна ~2 с
  tftStatic();
  if (oledOk) { oled.clearDisplay(); oled.display(); }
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
      Serial.printf("Mx:%.2f,My:%.2f,Mz:%.2f,Cx:%.2f,Cy:%.2f,Cz:%.2f\n", mx, my, mz, mcx, mcy, mcz);
  #elif PLOT_MODE == 4
      Serial.printf("Braw:%.1f,Bcal:%.1f,Heading:%.1f\n", rawB, calB, heading);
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

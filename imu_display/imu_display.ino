// Waveshare ESP32-S3-LCD-1.47B: показания IMU QMI8658 на дисплее ST7789
//  - "пузырьковый уровень": шарик скатывается в сторону наклона платы
//  - углы крена (Roll) и тангажа (Pitch) цифрами
//  - горизонтальные шкалы ускорения (g) и угловой скорости (°/с) по осям X, Y, Z
// Библиотеки: Arduino_GFX_Library (Wire входит в состав ядра ESP32)

#include <Arduino_GFX_Library.h>
#include <Wire.h>

// ---------- Дисплей (как в тестовом примере) ----------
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

// ---------- IMU QMI8658 ----------
// Линии I2C датчика на этой плате: по схеме это IO47 и IO48, но какая из них SDA,
// а какая SCL, программа определяет сама, перебирая оба варианта.
const int8_t  I2C_CANDIDATES[][2] = { {48, 47}, {47, 48} };   // {SDA, SCL}
const uint8_t IMU_ADDRESSES[]     = { 0x6B, 0x6A };
uint8_t imuAddr = 0;

const uint8_t REG_WHO_AM_I = 0x00;   // должен вернуть 0x05
const uint8_t REG_CTRL1    = 0x02;
const uint8_t REG_CTRL2    = 0x03;   // акселерометр: диапазон и частота
const uint8_t REG_CTRL3    = 0x04;   // гироскоп: диапазон и частота
const uint8_t REG_CTRL5    = 0x06;
const uint8_t REG_CTRL7    = 0x08;   // включение датчиков
const uint8_t REG_TEMP_L   = 0x33;   // дальше подряд: температура, ax, ay, az, gx, gy, gz
const uint8_t REG_RESET    = 0x60;

const float ACC_LSB_PER_G   = 8192.0f;  // диапазон ±4 g
const float GYR_LSB_PER_DPS = 64.0f;    // диапазон ±512 °/с

float gyroBias[3] = {0, 0, 0};          // смещение нуля гироскопа, считается при старте

// ---------- Параметры визуализации ----------
// Если шарик катится не туда, куда наклонена плата, поменяйте знак нужной константы.
const float DIR_X = 1.0f;
const float DIR_Y = 1.0f;

const float FILTER_ALPHA = 0.98f;       // доля гироскопа в комплементарном фильтре
const float MAX_TILT_DEG = 30.0f;       // наклон, при котором шарик у края круга
const float ACC_RANGE_G  = 2.0f;        // полный размах шкалы ускорения (±)
const float GYR_RANGE_DPS = 250.0f;     // полный размах шкалы гироскопа (±)

constexpr uint16_t rgb(uint8_t r, uint8_t g, uint8_t b) {
  return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
}
const uint16_t COL_BG     = rgb(0, 0, 0);
const uint16_t COL_GRID   = rgb(70, 70, 70);
const uint16_t COL_TEXT   = rgb(255, 255, 255);
const uint16_t COL_HEAD   = rgb(0, 220, 255);
const uint16_t COL_X      = rgb(255, 90, 90);
const uint16_t COL_Y      = rgb(90, 255, 90);
const uint16_t COL_Z      = rgb(90, 140, 255);
const uint16_t COL_LEVEL  = rgb(0, 255, 0);
const uint16_t COL_NEAR   = rgb(255, 220, 0);
const uint16_t COL_FAR    = rgb(255, 80, 0);

// Пузырьковый уровень
const int CX = 86, CY = 90;
const int R_OUT = 58, BALL_R = 7;
const int BALL_MAX = R_OUT - BALL_R - 2;   // максимальное смещение центра шарика
const int R_MID = BALL_MAX / 2;

// Горизонтальные шкалы
const int BAR_C = 68, BAR_HALF = 50, BAR_H = 10;

struct Bar {
  int16_t y;        // верхняя граница шкалы
  int16_t s, e;     // текущий закрашенный отрезок [s, e)
  uint16_t color;
};

void updateBar(Bar &b, float v, float range);
void drawBarGroup(Bar *bars, const char *title, int titleY);

Bar accBars[3] = { {211, BAR_C, BAR_C, COL_X}, {225, BAR_C, BAR_C, COL_Y}, {239, BAR_C, BAR_C, COL_Z} };
Bar gyrBars[3] = { {266, BAR_C, BAR_C, COL_X}, {280, BAR_C, BAR_C, COL_Y}, {294, BAR_C, BAR_C, COL_Z} };

// ---------- Работа с I2C ----------
int readReg(uint8_t addr, uint8_t reg) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom((uint16_t)addr, (size_t)1) != 1) return -1;
  return Wire.read();
}

bool readBytes(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint16_t)addr, (size_t)n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

bool writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

// Перебор пар пинов и адресов; при неверной паре в Serial могут появиться
// сообщения об ошибках I2C, это нормально.
bool imuFind() {
  for (size_t i = 0; i < sizeof(I2C_CANDIDATES) / sizeof(I2C_CANDIDATES[0]); i++) {
    if (i > 0) {
      Wire.end();
      delay(10);
    }
    Wire.begin(I2C_CANDIDATES[i][0], I2C_CANDIDATES[i][1], 400000);
    for (uint8_t a : IMU_ADDRESSES) {
      if (readReg(a, REG_WHO_AM_I) == 0x05) {
        imuAddr = a;
        Serial.printf("QMI8658 найден: SDA=GPIO%d, SCL=GPIO%d, адрес 0x%02X\n",
                      I2C_CANDIDATES[i][0], I2C_CANDIDATES[i][1], a);
        return true;
      }
    }
  }
  return false;
}

void imuConfigure() {
  writeReg(imuAddr, REG_RESET, 0xB0);      // программный сброс
  delay(30);
  writeReg(imuAddr, REG_CTRL1, 0x40);      // автоинкремент адреса при чтении
  writeReg(imuAddr, REG_CTRL7, 0x00);      // на время настройки датчики выключены
  writeReg(imuAddr, REG_CTRL2, 0x15);      // акселерометр: ±4 g, 250 Гц
  writeReg(imuAddr, REG_CTRL3, 0x55);      // гироскоп: ±512 °/с, 250 Гц
  writeReg(imuAddr, REG_CTRL5, 0x00);      // встроенные ФНЧ выключены
  writeReg(imuAddr, REG_CTRL7, 0x03);      // включаем акселерометр и гироскоп
  delay(60);                               // время запуска гироскопа
}

// Читает одну выборку: ускорение в g, угловая скорость в °/с, температура в °C
bool imuRead(float &ax, float &ay, float &az, float &gx, float &gy, float &gz, float &temp) {
  uint8_t b[14];
  if (!readBytes(imuAddr, REG_TEMP_L, b, 14)) return false;
  auto s16 = [&](int i) -> int16_t { return (int16_t)((b[i + 1] << 8) | b[i]); };
  temp = s16(0) / 256.0f;
  ax = s16(2)  / ACC_LSB_PER_G;
  ay = s16(4)  / ACC_LSB_PER_G;
  az = s16(6)  / ACC_LSB_PER_G;
  gx = s16(8)  / GYR_LSB_PER_DPS;
  gy = s16(10) / GYR_LSB_PER_DPS;
  gz = s16(12) / GYR_LSB_PER_DPS;
  return true;
}

// Плата должна неподвижно лежать, пока считается смещение нуля гироскопа
void calibrateGyro() {
  const int N = 200;
  double sum[3] = {0, 0, 0};
  int got = 0;
  for (int i = 0; i < N; i++) {
    float ax, ay, az, gx, gy, gz, t;
    if (imuRead(ax, ay, az, gx, gy, gz, t)) {
      sum[0] += gx; sum[1] += gy; sum[2] += gz;
      got++;
    }
    delay(5);
  }
  if (got > 0) for (int k = 0; k < 3; k++) gyroBias[k] = sum[k] / got;
}

// ---------- Рисование ----------
void drawGuides() {
  gfx->drawCircle(CX, CY, R_OUT, COL_GRID);
  gfx->drawCircle(CX, CY, R_MID, COL_GRID);
  gfx->drawFastHLine(CX - R_OUT, CY, 2 * R_OUT + 1, COL_GRID);
  gfx->drawFastVLine(CX, CY - R_OUT, 2 * R_OUT + 1, COL_GRID);
}

int ballX = CX, ballY = CY;
uint16_t ballColor = COL_LEVEL;
bool ballDrawn = false;

void updateBall(float rollDeg, float pitchDeg) {
  float dx = DIR_X * pitchDeg / MAX_TILT_DEG * BALL_MAX;
  float dy = DIR_Y * rollDeg  / MAX_TILT_DEG * BALL_MAX;
  float len = sqrtf(dx * dx + dy * dy);
  if (len > BALL_MAX) { dx *= BALL_MAX / len; dy *= BALL_MAX / len; }
  int nx = CX + (int)lroundf(dx);
  int ny = CY + (int)lroundf(dy);

  float tilt = sqrtf(rollDeg * rollDeg + pitchDeg * pitchDeg);
  uint16_t col = (tilt < 2.0f) ? COL_LEVEL : (tilt < 10.0f ? COL_NEAR : COL_FAR);

  if (ballDrawn && nx == ballX && ny == ballY && col == ballColor) return;

  if (ballDrawn) gfx->fillCircle(ballX, ballY, BALL_R + 1, COL_BG);   // стираем старый шарик
  drawGuides();                                                        // восстанавливаем линии под ним
  gfx->fillCircle(nx, ny, BALL_R, col);
  ballX = nx; ballY = ny; ballColor = col; ballDrawn = true;
}

// Шкала обновляется инкрементально: перерисовывается только изменившийся кусок
void updateBar(Bar &b, float v, float range) {
  float k = v / range;
  if (k > 1.0f) k = 1.0f;
  if (k < -1.0f) k = -1.0f;
  int px = (int)lroundf(k * BAR_HALF);
  int ns = (px >= 0) ? BAR_C : BAR_C + px;
  int ne = (px >= 0) ? BAR_C + px : BAR_C;
  if (ns == b.s && ne == b.e) return;

  if (b.s < ns) gfx->fillRect(b.s, b.y, ns - b.s, BAR_H, COL_BG);
  if (ne < b.e) gfx->fillRect(ne, b.y, b.e - ne, BAR_H, COL_BG);
  if (ns < b.s) gfx->fillRect(ns, b.y, b.s - ns, BAR_H, b.color);
  if (b.e < ne) gfx->fillRect(b.e, b.y, ne - b.e, BAR_H, b.color);
  b.s = ns; b.e = ne;
  gfx->drawFastVLine(BAR_C, b.y - 2, BAR_H + 4, COL_TEXT);          // метка нуля
}

void printValue(int x, int y, const char *fmt, float v, uint16_t color) {
  char buf[16];
  snprintf(buf, sizeof(buf), fmt, v);
  gfx->setTextColor(color, COL_BG);
  gfx->setCursor(x, y);
  gfx->print(buf);
}

void drawBarGroup(Bar *bars, const char *title, int titleY) {
  gfx->setTextSize(1);
  gfx->setTextColor(COL_HEAD, COL_BG);
  gfx->setCursor(4, titleY);
  gfx->print(title);
  const char names[3] = {'X', 'Y', 'Z'};
  for (int i = 0; i < 3; i++) {
    char label[2] = {names[i], '\0'};
    gfx->setTextColor(bars[i].color, COL_BG);
    gfx->setCursor(4, bars[i].y + 1);
    gfx->print(label);
    gfx->drawRect(BAR_C - BAR_HALF - 1, bars[i].y - 1, 2 * BAR_HALF + 3, BAR_H + 2, COL_GRID);
    gfx->drawFastVLine(BAR_C, bars[i].y - 2, BAR_H + 4, COL_TEXT);
  }
}

void drawStaticScreen() {
  gfx->fillScreen(COL_BG);

  gfx->setTextSize(2);
  gfx->setTextColor(COL_HEAD, COL_BG);
  gfx->setCursor(4, 4);
  gfx->print("QMI8658");

  drawGuides();

  gfx->setTextSize(2);
  gfx->setTextColor(COL_TEXT, COL_BG);
  gfx->setCursor(4, 158);
  gfx->print("Roll");
  gfx->setCursor(4, 178);
  gfx->print("Pitch");
  gfx->setTextSize(1);
  gfx->setTextColor(COL_GRID, COL_BG);
  gfx->setCursor(150, 163);
  gfx->print("deg");
  gfx->setCursor(150, 183);
  gfx->print("deg");

  drawBarGroup(accBars, "ACCEL, g", 199);
  drawBarGroup(gyrBars, "GYRO, dps", 254);
}

// ---------- Основная программа ----------
void showError(const char *msg) {
  gfx->fillScreen(COL_BG);
  gfx->setTextSize(2);
  gfx->setTextColor(COL_FAR, COL_BG);
  gfx->setCursor(4, 20);
  gfx->println("IMU");
  gfx->println("not found!");
  gfx->setTextSize(1);
  gfx->setTextColor(COL_TEXT, COL_BG);
  gfx->setCursor(4, 80);
  gfx->println(msg);
}

void setup() {
  Serial.begin(115200);

  pinMode(LCD_BL, OUTPUT);
  digitalWrite(LCD_BL, HIGH);

  if (!gfx->begin()) {
    Serial.println("Ошибка инициализации дисплея!");
    while (true) delay(100);
  }
  gfx->fillScreen(COL_BG);

  if (!imuFind()) {
    Serial.println("QMI8658 не найден ни на одной паре пинов. Проверьте схему платы.");
    showError("Check I2C pins in sketch");
    while (true) delay(100);
  }
  imuConfigure();

  gfx->setTextSize(2);
  gfx->setTextColor(COL_NEAR, COL_BG);
  gfx->setCursor(4, 20);
  gfx->println("Hold still");
  gfx->println("calibrating");
  calibrateGyro();

  drawStaticScreen();
}

void loop() {
  static float roll = 0, pitch = 0;
  static bool first = true;
  static uint32_t lastUs = micros();
  static uint32_t lastTextMs = 0;
  static uint32_t lastSerialMs = 0;

  float ax, ay, az, gx, gy, gz, temp;
  if (!imuRead(ax, ay, az, gx, gy, gz, temp)) {
    delay(10);
    return;
  }
  gx -= gyroBias[0];
  gy -= gyroBias[1];
  gz -= gyroBias[2];

  uint32_t now = micros();
  float dt = (now - lastUs) * 1e-6f;
  lastUs = now;
  if (dt > 0.1f) dt = 0.1f;

  // Наклон по акселерометру (устойчив, но шумит при движении)
  float accRoll  = atan2f(ay, az) * RAD_TO_DEG;
  float accPitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;

  // Комплементарный фильтр: гироскоп даёт быстрые изменения, акселерометр удерживает ноль
  if (first) {
    roll = accRoll;
    pitch = accPitch;
    first = false;
  } else {
    roll  = FILTER_ALPHA * (roll  + gx * dt) + (1.0f - FILTER_ALPHA) * accRoll;
    pitch = FILTER_ALPHA * (pitch + gy * dt) + (1.0f - FILTER_ALPHA) * accPitch;
  }

  // Графика обновляется на каждом проходе
  updateBall(roll, pitch);
  updateBar(accBars[0], ax, ACC_RANGE_G);
  updateBar(accBars[1], ay, ACC_RANGE_G);
  updateBar(accBars[2], az, ACC_RANGE_G);
  updateBar(gyrBars[0], gx, GYR_RANGE_DPS);
  updateBar(gyrBars[1], gy, GYR_RANGE_DPS);
  updateBar(gyrBars[2], gz, GYR_RANGE_DPS);

  // Числа обновляем реже, около 10 раз в секунду
  uint32_t ms = millis();
  if (ms - lastTextMs >= 100) {
    lastTextMs = ms;

    gfx->setTextSize(2);
    printValue(64, 158, "%+6.1f", roll, COL_TEXT);
    printValue(64, 178, "%+6.1f", pitch, COL_TEXT);

    gfx->setTextSize(1);
    printValue(112, 8, "%5.1f C", temp, COL_GRID);
    printValue(124, 212, "%+6.2f", ax, COL_X);
    printValue(124, 226, "%+6.2f", ay, COL_Y);
    printValue(124, 240, "%+6.2f", az, COL_Z);
    printValue(124, 267, "%+7.1f", gx, COL_X);
    printValue(124, 281, "%+7.1f", gy, COL_Y);
    printValue(124, 295, "%+7.1f", gz, COL_Z);
  }

  // Данные для Serial Plotter (Инструменты -> Монитор порта / Плоттер)
  if (ms - lastSerialMs >= 50) {
    lastSerialMs = ms;
    Serial.printf("roll:%.1f pitch:%.1f ax:%.2f ay:%.2f az:%.2f\n", roll, pitch, ax, ay, az);
  }

  delay(5);
}
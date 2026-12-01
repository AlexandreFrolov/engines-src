#include <Wire.h>

#define SDA_PIN 8
#define SCL_PIN 9
#define INT_PIN 18

#define MPU 0x68
#define AK  0x0C

// Что выводить в Serial Plotter:
// 0 = акселерометр (g), 1 = гироскоп (°/с), 2 = магнитометр (мкТл),
// 3 = всё сразу (масштабы разные, графики будут сжаты)
#define PLOT_MODE 0

// Диагностические сообщения при старте (в Plotter лучше выключить)
#define DEBUG_INFO 0

// Коэффициенты для выбранных диапазонов
const float ACC_SENS = 8192.0f;   // ±4 g     -> LSB/g
const float GYR_SENS = 65.5f;     // ±500 °/с -> LSB/(°/с)
const float MAG_SENS = 0.15f;     // 16 бит   -> мкТл/LSB

volatile bool dataReady = false;
float asa[3] = {1, 1, 1};         // заводская подстройка магнитометра
float mx = 0, my = 0, mz = 0;     // последнее значение магнитометра

void IRAM_ATTR onMpuInt() { dataReady = true; }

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

bool initMag() {
  uint8_t id;
  if (!rd(AK, 0x00, &id, 1) || id != 0x48) return false;   // WIA AK8963 = 0x48

  wr(AK, 0x0A, 0x00); delay(10);                            // power down
  wr(AK, 0x0A, 0x0F); delay(10);                            // Fuse ROM
  uint8_t c[3];
  rd(AK, 0x10, c, 3);                                       // ASA X, Y, Z
  for (int i = 0; i < 3; i++) asa[i] = (c[i] - 128) / 256.0f + 1.0f;
  wr(AK, 0x0A, 0x00); delay(10);
  wr(AK, 0x0A, 0x16);                                       // 16 бит, непрерывный 100 Гц
  delay(10);
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Wire.begin(SDA_PIN, SCL_PIN, 400000);

  wr(MPU, 0x6B, 0x80); delay(100);   // сброс устройства
  wr(MPU, 0x6B, 0x01); delay(100);   // выход из сна, тактирование от PLL

#if DEBUG_INFO
  uint8_t id = 0;
  rd(MPU, 0x75, &id, 1);
  Serial.printf("WHO_AM_I = 0x%02X\n", id);
#endif

  wr(MPU, 0x1B, 0x08);   // гироскоп ±500 °/с
  wr(MPU, 0x1C, 0x08);   // акселерометр ±4 g
  wr(MPU, 0x1A, 0x03);   // ФНЧ гироскопа 41 Гц, внутренняя частота 1 кГц
  wr(MPU, 0x1D, 0x03);   // ФНЧ акселерометра 44,8 Гц
  wr(MPU, 0x19, 9);      // SMPLRT_DIV: 1000/(1+9) = 100 Гц
  wr(MPU, 0x37, 0x32);   // bypass + защёлка INT + сброс флага любым чтением

  bool magOk = initMag();
#if DEBUG_INFO
  Serial.println(magOk ? "AK8963 найден" : "AK8963 не отвечает");
#endif
  (void)magOk;

  // Сначала подключаем прерывание, и только потом разрешаем Data Ready
  pinMode(INT_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(INT_PIN), onMpuInt, RISING);
  wr(MPU, 0x38, 0x01);   // INT_ENABLE: Data Ready

  uint8_t dummy;
  rd(MPU, 0x3A, &dummy, 1);   // INT_STATUS: сбросить возможный висящий флаг
  dataReady = true;           // принудительно прочитать первый раз
}

void loop() {
  static uint32_t last = 0;

  // Резервный опрос: если INT не пришёл за 50 мс, читаем всё равно
  if (!dataReady && millis() - last > 50) dataReady = true;
  if (!dataReady) return;
  dataReady = false;
  last = millis();

  uint8_t b[14];
  if (!rd(MPU, 0x3B, b, 14)) return;   // чтение сбрасывает INT

  auto s16 = [&](int i) { return (int16_t)((b[i] << 8) | b[i + 1]); };
  float ax = s16(0)  / ACC_SENS, ay = s16(2)  / ACC_SENS, az = s16(4)  / ACC_SENS;
  float gx = s16(8)  / GYR_SENS, gy = s16(10) / GYR_SENS, gz = s16(12) / GYR_SENS;

  uint8_t st;
  if (rd(AK, 0x02, &st, 1) && (st & 0x01)) {         // ST1: данные готовы
    uint8_t m[7];
    if (rd(AK, 0x03, m, 7) && !(m[6] & 0x08)) {      // ST2: нет переполнения
      mx = (int16_t)((m[1] << 8) | m[0]) * MAG_SENS * asa[0];
      my = (int16_t)((m[3] << 8) | m[2]) * MAG_SENS * asa[1];
      mz = (int16_t)((m[5] << 8) | m[4]) * MAG_SENS * asa[2];
    }
  }

  // Вывод в формате Serial Plotter: "имя:значение,имя:значение"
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
}
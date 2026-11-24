// VL53L0X: измерение расстояния с медианным фильтром, вывод в Serial
// Плата: ESP32-S3-DevKitC-1 (ядро ESP32 3.x)
// Библиотека: VL53L0X by Pololu
// Подключение: VIN->3V3, GND->GND, SCL->GPIO9, SDA->GPIO8, XSHUT->3V3

#include <Wire.h>
#include <VL53L0X.h>

#define SDA_PIN 8
#define SCL_PIN 9

const int  N = 5;                 // число замеров для медианы (нечётное)
const unsigned long PERIOD = 200; // период вывода, мс

VL53L0X sensor;

// Медиана из N замеров.
// Возвращает: расстояние в мм,
//             -1 если цели нет,
//             -2 если датчик не отвечает (таймаут)
int readDistanceMM() {
  uint16_t v[N];
  int cnt = 0;
  int timeouts = 0;

  for (int i = 0; i < N; i++) {
    uint16_t d = sensor.readRangeContinuousMillimeters();
    if (sensor.timeoutOccurred()) {
      timeouts++;
    } else if (d < 8190) {
      v[cnt++] = d;
    }
  }

  if (cnt == 0) return (timeouts == N) ? -2 : -1;

  // сортировка вставками
  for (int i = 1; i < cnt; i++) {
    uint16_t x = v[i];
    int j = i - 1;
    while (j >= 0 && v[j] > x) { v[j + 1] = v[j]; j--; }
    v[j + 1] = x;
  }
  return v[cnt / 2];
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);          // 100 кГц: надёжнее на макетке

  sensor.setTimeout(500);
  if (!sensor.init()) {
    Serial.println("Не удалось инициализировать VL53L0X");
    while (true) delay(100);
  }

//sensor.setSignalRateLimit(0.1);
  sensor.setVcselPulsePeriod(VL53L0X::VcselPeriodPreRange, 18);
  sensor.setVcselPulsePeriod(VL53L0X::VcselPeriodFinalRange, 14);
  sensor.setMeasurementTimingBudget(100000);   // 100 мс, замер дольше, зато дальше видит

  sensor.setSignalRateLimit(0.1);             // повышенная чувствительность
  //sensor.setMeasurementTimingBudget(50000);   // 50 мс на замер
  sensor.startContinuous();
  Serial.println("VL53L0X готов");
}

void loop() {
  int d = readDistanceMM();

  if (d == -2) {
    Serial.println("Ошибка: датчик не отвечает (таймаут)");
  } else if (d == -1) {
    Serial.println("Нет цели");
  } else {
    Serial.printf("Расстояние: %d мм (%.1f см)\n", d, d / 10.0);
  }

  delay(PERIOD);
}
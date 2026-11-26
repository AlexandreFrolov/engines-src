// VL53L1X: измерение расстояния с медианным фильтром, вывод в Serial
// Плата: ESP32-S3-DevKitC-1 (ядро ESP32 3.x)
// Библиотека: VL53L1X by Pololu
// Подключение: VIN->3V3, GND->GND, SCL->GPIO9, SDA->GPIO8, XSHUT->3V3

#include <Wire.h>
#include <VL53L1X.h>

#define SDA_PIN 8
#define SCL_PIN 9

const int  N = 5;                  // число замеров для медианы (нечётное)
const unsigned long PERIOD = 100;  // пауза между выводами, мс

// Режим дальности: Short (~1,3 м), Medium (~3 м), Long (~4 м)
const VL53L1X::DistanceMode MODE = VL53L1X::Long;
//const VL53L1X::DistanceMode MODE = VL53L1X::Short;
//const VL53L1X::DistanceMode MODE = VL53L1X::Medium;

// Бюджет замера, мкс. Для Long разумно 50000..100000.
// Период непрерывных замеров должен быть не меньше бюджета.
const uint32_t TIMING_BUDGET_US = 100000;

// true -> при невалидном замере печатать код статуса (для отладки)
const bool DEBUG_STATUS = true;

// Калибровка по линейке (подберите под свой экземпляр)
const float OFFSET_MM = 41.0;   // постоянное смещение
const float SCALE     = 1.02;   // масштабный коэффициент

VL53L1X sensor;

// Медиана из N замеров.
// Возвращает: расстояние в мм,
//             -1 если цели нет,
//             -2 если датчик не отвечает (таймаут)
int readDistanceMM() {
  uint16_t v[N];
  int cnt = 0;
  int timeouts = 0;

  for (int i = 0; i < N; i++) {
    uint16_t d = sensor.read();                 // ждёт готовности нового замера
    if (sensor.timeoutOccurred()) {
      timeouts++;
    } else if (sensor.ranging_data.range_status == VL53L1X::RangeValid) {
      v[cnt++] = d;
    } else if (DEBUG_STATUS) {
      Serial.printf("  статус замера: %d (%s)\n",
                    sensor.ranging_data.range_status,
                    VL53L1X::rangeStatusToString(sensor.ranging_data.range_status));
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
    Serial.println("Не удалось инициализировать VL53L1X");
    while (true) delay(100);
  }

  sensor.setDistanceMode(MODE);
  sensor.setMeasurementTimingBudget(TIMING_BUDGET_US);
  sensor.startContinuous(TIMING_BUDGET_US / 1000);   // период в мс
  Serial.println("VL53L1X готов");
}

/*
void loop() {
  int d = readDistanceMM();

  if (d == -2) {
    Serial.println("Ошибка: датчик не отвечает (таймаут)");
  } else if (d == -1) {
    Serial.println("Нет цели");
  } else {
    float real = (d - OFFSET_MM) * SCALE;
    if (real < 0) real = 0;
    Serial.printf("Расстояние: %.0f мм (%.1f см)\n", real, real / 10.0);
  }

  delay(PERIOD);
}
*/

void loop() {
  uint16_t d = sensor.read();
  Serial.printf("%u мм | статус: %d | сигнал: %.2f MCPS | фон: %.2f MCPS\n",
                d,
                sensor.ranging_data.range_status,
                sensor.ranging_data.peak_signal_count_rate_MCPS,
                sensor.ranging_data.ambient_count_rate_MCPS);
  delay(300);
}
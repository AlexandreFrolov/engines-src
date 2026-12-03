/*
 * Калибровка магнитометра AK8963 (MPU-92/65) на ESP32-S3 БЕЗ КНОПОК.
 *
 * Как это работает (кнопки не нужны):
 *   1. После старта сразу начинается сбор данных: вращайте плату "восьмёрками" во всех плоскостях.
 *      Сбор закончится сам, когда сфера покрыта (>= 24 из 26 направлений), либо по таймауту.
 *   2. Скетч считает калибровку (подгонка эллипсоида, при неудаче - min/max).
 *   3. Если результат хороший (разброс |B| <= 5 %, покрытие >= 18/26) - он сам сохраняется во flash (NVS).
 *      Если плохой - через 6 с сбор начинается заново.
 *   4. Дальше режим LIVE: показывает |B| до/после калибровки, курс и облако точек (должна получиться окружность).
 *
 * Команды в Serial Monitor (115200), необязательные:
 *   c - начать калибровку заново      q - отменить сбор, перейти в LIVE
 *   e - стереть сохранённую калибровку   d - вывести точки в CSV (для подгонки на ПК)
 *
 * Серийный плоттер: SERIAL_PLOT 1 шлёт Mx,My,Mz (сырые) и Cx,Cy,Cz (калиброванные) 25 раз в секунду.
 * Для чтения текстовых сообщений калибровки оставьте 0.
 */

#include <SPI.h>
#include <Wire.h>
#include <Preferences.h>
#include <math.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <Adafruit_SSD1306.h>

#define SDA_PIN   8
#define SCL_PIN   9
#define INT_PIN   18        // не используется: у магнитометра свой флаг DRDY

#define TFT_CS    10
#define TFT_MOSI  11
#define TFT_SCK   12
#define TFT_DC    13
#define TFT_RST   14
#define TFT_TAB   INITR_144GREENTAB   // если картинка смещена: INITR_BLACKTAB

#define OLED_ADDR 0x3C
#define MPU       0x68
#define AK        0x0C

// ---------- Настройки ----------
#define SERIAL_PLOT   0     // 1 = слать данные в Serial Plotter
//#define AUTO_START    1     // 1 = калибровка при каждом включении; 0 = только если нет сохранённой
#define AUTO_START    0     // 1 = калибровка при каждом включении; 0 = только если нет сохранённой


static const int      MAX_PTS         = 1500;     // максимум точек в облаке
static const uint32_t COLLECT_TIMEOUT = 120000;   // мс, максимум времени на сбор
static const int      AUTO_MIN_PTS    = 600;      // автозавершение: минимум точек...
static const int      AUTO_MIN_COVER  = 24;       // ...и покрытие не меньше 24 из 26
static const float    MIN_STEP_UT     = 1.5f;     // новая точка, если отстоит от прошлой на столько мкТл
static const float    MAX_FIELD_UT    = 300.0f;   // выбросы выше этого значения отбрасываются
static const float    GOOD_SPREAD     = 5.0f;     // % : допустимый разброс |B| для автосохранения
static const int      GOOD_COVER      = 18;       // минимальное покрытие для автосохранения
static const uint32_t RESULT_SHOW_MS  = 6000;     // сколько показывать результат

// ==== MATH BEGIN =======================================================
// Математика калибровки

struct MagCal {
  uint32_t magic;       // MAG_MAGIC, если калибровка действительна
  float c[3];           // hard iron: смещение, мкТл
  float M[3][3];        // soft iron: матрица 3x3
};
static const uint32_t MAG_MAGIC = 0x4D414731;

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

// Метод Гаусса-Жордана с выбором главного элемента. Расширенная матрица n x (n+1),
// правая часть в столбце n, решение возвращается туда же.
static bool solveLinear(double A[9][10], int n) {
  for (int i = 0; i < n; i++) {
    int piv = i;
    for (int r = i + 1; r < n; r++)
      if (fabs(A[r][i]) > fabs(A[piv][i])) piv = r;
    if (fabs(A[piv][i]) < 1e-12) return false;
    if (piv != i)
      for (int c = 0; c <= n; c++) { double t = A[i][c]; A[i][c] = A[piv][c]; A[piv][c] = t; }
    for (int r = 0; r < n; r++) {
      if (r == i) continue;
      double f = A[r][i] / A[i][i];
      for (int c = i; c <= n; c++) A[r][c] -= f * A[i][c];
    }
  }
  for (int i = 0; i < n; i++) A[i][n] /= A[i][i];
  return true;
}

// Собственные значения/векторы симметричной 3x3 матрицы (метод Якоби)
static void jacobi3(double a[3][3], double w[3], double V[3][3]) {
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) V[i][j] = (i == j) ? 1.0 : 0.0;
  for (int sweep = 0; sweep < 40; sweep++) {
    double off = a[0][1] * a[0][1] + a[0][2] * a[0][2] + a[1][2] * a[1][2];
    if (off < 1e-24) break;
    for (int p = 0; p < 2; p++) {
      for (int q = p + 1; q < 3; q++) {
        if (fabs(a[p][q]) < 1e-30) continue;
        double theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
        double t = ((theta >= 0) ? 1.0 : -1.0) / (fabs(theta) + sqrt(theta * theta + 1.0));
        double c = 1.0 / sqrt(t * t + 1.0), s = t * c;
        for (int k = 0; k < 3; k++) {
          double akp = a[k][p], akq = a[k][q];
          a[k][p] = c * akp - s * akq;
          a[k][q] = s * akp + c * akq;
        }
        for (int k = 0; k < 3; k++) {
          double apk = a[p][k], aqk = a[q][k];
          a[p][k] = c * apk - s * aqk;
          a[q][k] = s * apk + c * aqk;
        }
        for (int k = 0; k < 3; k++) {
          double vkp = V[k][p], vkq = V[k][q];
          V[k][p] = c * vkp - s * vkq;
          V[k][q] = s * vkp + c * vkq;
        }
      }
    }
  }
  for (int i = 0; i < 3; i++) w[i] = a[i][i];
}

// Подгонка эллипсоида a x^2 + b y^2 + c z^2 + 2f yz + 2g xz + 2h xy + 2p x + 2q y + 2r z = 1
static bool fitEllipsoid(const float (*P)[3], int n, MagCal &out) {
  if (n < 50) return false;

  // Предварительная нормировка (центр по min/max и средний радиус) для устойчивости
  float mn[3], mx[3];
  for (int i = 0; i < 3; i++) { mn[i] = mx[i] = P[0][i]; }
  for (int k = 1; k < n; k++)
    for (int i = 0; i < 3; i++) {
      if (P[k][i] < mn[i]) mn[i] = P[k][i];
      if (P[k][i] > mx[i]) mx[i] = P[k][i];
    }
  double c0[3];
  for (int i = 0; i < 3; i++) c0[i] = 0.5 * (mn[i] + mx[i]);
  double s = 0;
  for (int k = 0; k < n; k++) {
    double d0 = P[k][0] - c0[0], d1 = P[k][1] - c0[1], d2 = P[k][2] - c0[2];
    s += sqrt(d0 * d0 + d1 * d1 + d2 * d2);
  }
  s /= n;
  if (s < 1e-3) return false;

  // Нормальные уравнения (D^T D) v = D^T 1
  double N[9][10];
  for (int a = 0; a < 9; a++) for (int b = 0; b < 10; b++) N[a][b] = 0;
  for (int k = 0; k < n; k++) {
    double x = (P[k][0] - c0[0]) / s, y = (P[k][1] - c0[1]) / s, z = (P[k][2] - c0[2]) / s;
    double d[9] = { x * x, y * y, z * z, 2 * y * z, 2 * x * z, 2 * x * y, 2 * x, 2 * y, 2 * z };
    for (int a = 0; a < 9; a++) {
      for (int b = 0; b < 9; b++) N[a][b] += d[a] * d[b];
      N[a][9] += d[a];
    }
  }
  if (!solveLinear(N, 9)) return false;
  double v[9];
  for (int i = 0; i < 9; i++) v[i] = N[i][9];

  double A[3][3] = { { v[0], v[5], v[4] }, { v[5], v[1], v[3] }, { v[4], v[3], v[2] } };
  double p[3] = { v[6], v[7], v[8] };

  // t = A^-1 p, центр (в нормированных координатах) = -t
  double T[9][10];
  for (int a = 0; a < 9; a++) for (int b = 0; b < 10; b++) T[a][b] = 0;
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) T[i][j] = A[i][j];
    T[i][3] = p[i];
  }
  if (!solveLinear(T, 3)) return false;
  double t[3] = { T[0][3], T[1][3], T[2][3] };

  double k = 1.0 + p[0] * t[0] + p[1] * t[1] + p[2] * t[2];
  if (k <= 1e-9) return false;

  double An[3][3];
  for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) An[i][j] = A[i][j] / k;

  double w[3], V[3][3];
  jacobi3(An, w, V);
  for (int i = 0; i < 3; i++)
    if (!(w[i] > 0.1 && w[i] < 10.0)) return false;   // не эллипсоид или слишком сильное искажение

  double sq[3][3];
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) {
      double acc = 0;
      for (int m = 0; m < 3; m++) acc += V[i][m] * sqrt(w[m]) * V[j][m];
      sq[i][j] = acc;
    }

  double cr[3];
  for (int i = 0; i < 3; i++) cr[i] = c0[i] - s * t[i];

  // Масштаб B подбираем так, чтобы средний |m_cal| равнялся среднему расстоянию до центра
  double R0 = 0, R1 = 0;
  for (int q = 0; q < n; q++) {
    double d[3] = { P[q][0] - cr[0], P[q][1] - cr[1], P[q][2] - cr[2] };
    R0 += sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
    double e[3];
    for (int i = 0; i < 3; i++) e[i] = (sq[i][0] * d[0] + sq[i][1] * d[1] + sq[i][2] * d[2]) / s;
    R1 += sqrt(e[0] * e[0] + e[1] * e[1] + e[2] * e[2]);
  }
  if (R1 < 1e-9) return false;
  double B = R0 / R1;

  out.magic = MAG_MAGIC;
  for (int i = 0; i < 3; i++) {
    out.c[i] = (float)cr[i];
    for (int j = 0; j < 3; j++) out.M[i][j] = (float)(B * sq[i][j] / s);
  }
  return true;
}

// Простой метод min/max: hard iron + масштаб по осям
static bool calMinMax(const float (*P)[3], int n, MagCal &out) {
  if (n < 10) return false;
  float mn[3], mx[3];
  for (int i = 0; i < 3; i++) { mn[i] = mx[i] = P[0][i]; }
  for (int k = 1; k < n; k++)
    for (int i = 0; i < 3; i++) {
      if (P[k][i] < mn[i]) mn[i] = P[k][i];
      if (P[k][i] > mx[i]) mx[i] = P[k][i];
    }
  float delta[3], avg = 0;
  for (int i = 0; i < 3; i++) { delta[i] = 0.5f * (mx[i] - mn[i]); avg += delta[i]; }
  avg /= 3.0f;
  calIdentity(out);
  for (int i = 0; i < 3; i++) {
    if (delta[i] < 1e-3f) return false;
    out.c[i] = 0.5f * (mx[i] + mn[i]);
    out.M[i][i] = avg / delta[i];
  }
  out.magic = MAG_MAGIC;
  return true;
}

// Разброс длины вектора после калибровки, % (std / mean)
static float normSpread(const float (*P)[3], int n, const MagCal &k) {
  if (n < 2) return 0;
  double s = 0, s2 = 0;
  for (int i = 0; i < n; i++) {
    float o[3];
    calApply(k, P[i], o);
    double r = sqrt((double)o[0] * o[0] + (double)o[1] * o[1] + (double)o[2] * o[2]);
    s += r; s2 += r * r;
  }
  double m = s / n, var = s2 / n - m * m;
  if (var < 0) var = 0;
  return (float)(100.0 * sqrt(var) / m);
}
// ==== MATH END =========================================================

// ---------- Дисплеи ----------
Adafruit_ST7735  tft(&SPI, TFT_CS, TFT_DC, TFT_RST);
Adafruit_SSD1306 oled(128, 64, &Wire, -1);
bool oledOk = false;

#define COL_GRAY 0x4208
#define COL_DARK 0x2104
#define COL_ORNG 0xFD20

// Три графика 56x56 на TFT 128x128: XY, XZ сверху, YZ слева снизу; справа внизу текст
static const int PS = 56;
static const int PXs[3] = { 4, 68, 4 };
static const int PYs[3] = { 12, 12, 70 };

// ---------- Состояние ----------
enum State { ST_COLLECT, ST_RESULT, ST_LIVE };
State state = ST_LIVE;

Preferences prefs;
MagCal cal;           // действующая калибровка
MagCal newCal;        // результат последнего расчёта
const char *newMethod = "";
float spreadBefore = 0, spreadAfter = 0;
bool resultSaved = false;

float pts[MAX_PTS][3];
int nPts = 0;
float mn[3], mx[3];
uint32_t tStart = 0, tResult = 0, tPlotClear = 0;
int covBins = 0;

float asa[3] = { 1, 1, 1 };
float rawNorm = 0, calNorm = 0, heading = 0;

// ---------- I²C (имена и сигнатуры как в вашем скетче) ----------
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

// ---------- Магнитометр ----------
bool initMag() {
  uint8_t id;
  if (!rd(AK, 0x00, &id, 1) || id != 0x48) return false;

  wr(AK, 0x0B, 0x01); delay(10);                 // soft reset AK8963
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

bool initMpuBypass() {
  wr(MPU, 0x6B, 0x80); delay(100);   // сброс
  wr(MPU, 0x6B, 0x01); delay(100);   // выход из сна, PLL
  wr(MPU, 0x6A, 0x00);               // I2C master выключен
  wr(MPU, 0x37, 0x32);               // bypass (как в вашем скетче); прерывание не включаем
  delay(10);
  uint8_t id = 0;
  rd(MPU, 0x75, &id, 1);
  Serial.printf("WHO_AM_I = 0x%02X (0x71 = 9250, 0x73 = 9255/9265, 0x70 = 6500 без магнитометра)\n", id);
  return initMag();
}

// true, если получена новая достоверная выборка (мкТл, с учётом ASA)
bool readMag(float v[3]) {
  uint8_t st;
  if (!rd(AK, 0x02, &st, 1) || !(st & 0x01)) return false;   // DRDY
  uint8_t m[7];
  if (!rd(AK, 0x03, m, 7)) return false;                     // ST2 прочитан - датчик обновится
  if (m[6] & 0x08) return false;                             // HOFL: переполнение
  v[0] = (int16_t)((m[1] << 8) | m[0]) * 0.15f * asa[0];
  v[1] = (int16_t)((m[3] << 8) | m[2]) * 0.15f * asa[1];
  v[2] = (int16_t)((m[5] << 8) | m[4]) * 0.15f * asa[2];
  return true;
}

// ---------- NVS ----------
void saveCal() {
  prefs.begin("magcal", false);
  prefs.putBytes("cal", &cal, sizeof(cal));
  prefs.end();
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
void eraseCal() {
  prefs.begin("magcal", false);
  prefs.remove("cal");
  prefs.end();
  calIdentity(cal);
}

// ---------- Покрытие сферы ----------
static inline int bin3(float x) { return x > 0.4f ? 2 : (x < -0.4f ? 0 : 1); }

int coverageBins() {
  int cnt[27] = { 0 };
  float c[3] = { 0.5f * (mn[0] + mx[0]), 0.5f * (mn[1] + mx[1]), 0.5f * (mn[2] + mx[2]) };
  for (int k = 0; k < nPts; k++) {
    float d0 = pts[k][0] - c[0], d1 = pts[k][1] - c[1], d2 = pts[k][2] - c[2];
    float r = sqrtf(d0 * d0 + d1 * d1 + d2 * d2);
    if (r < 1e-3f) continue;
    cnt[bin3(d0 / r) * 9 + bin3(d1 / r) * 3 + bin3(d2 / r)]++;
  }
  int cov = 0;
  for (int i = 0; i < 27; i++)
    if (i != 13 && cnt[i] >= 3) cov++;
  return cov;   // из 26
}

// ---------- Расчёт калибровки ----------
void computeCalibration() {
  MagCal ident;
  calIdentity(ident);
  spreadBefore = normSpread(pts, nPts, ident);

  MagCal fit, mm;
  bool okFit = fitEllipsoid(pts, nPts, fit);
  bool okMM = calMinMax(pts, nPts, mm);
  float sFit = okFit ? normSpread(pts, nPts, fit) : 1e9f;
  float sMM = okMM ? normSpread(pts, nPts, mm) : 1e9f;

  if (okFit && sFit <= sMM) {
    newCal = fit; newMethod = "ellipsoid"; spreadAfter = sFit;
  } else if (okMM) {
    newCal = mm; newMethod = "minmax"; spreadAfter = sMM;
  } else {
    calIdentity(newCal); newMethod = "FAILED"; spreadAfter = spreadBefore;
  }

  Serial.printf("\n--- Calibration (%s), points %d, coverage %d/26 ---\n", newMethod, nPts, covBins);
  Serial.printf("spread before %.1f %%, after %.1f %%\n", spreadBefore, spreadAfter);
  Serial.printf("const float MAG_B[3] = {%.4ff, %.4ff, %.4ff};\n", newCal.c[0], newCal.c[1], newCal.c[2]);
  Serial.println("const float MAG_M[3][3] = {");
  for (int i = 0; i < 3; i++)
    Serial.printf("  {%.5ff, %.5ff, %.5ff},\n", newCal.M[i][0], newCal.M[i][1], newCal.M[i][2]);
  Serial.println("};");
}

// ---------- TFT ----------
// Текст фиксированной ширины (maxc символов), чтобы старый текст затирался
void tftTxt(int x, int y, int maxc, uint16_t col, const char *s) {
  char buf[40];
  snprintf(buf, sizeof(buf), "%-*.*s", maxc, maxc, s);
  tft.setTextSize(1);
  tft.setTextColor(col, ST77XX_BLACK);
  tft.setCursor(x, y);
  tft.print(buf);
}

void plotFrames() {
  static const char *lbl[3] = { "XY", "XZ", "YZ" };
  for (int i = 0; i < 3; i++) {
    tft.fillRect(PXs[i], PYs[i], PS, PS, ST77XX_BLACK);
    tft.drawRect(PXs[i] - 1, PYs[i] - 1, PS + 2, PS + 2, COL_GRAY);
    tft.drawFastHLine(PXs[i], PYs[i] + PS / 2, PS, COL_DARK);
    tft.drawFastVLine(PXs[i] + PS / 2, PYs[i], PS, COL_DARK);
    tft.setTextSize(1);
    tft.setTextColor(COL_GRAY, ST77XX_BLACK);
    tft.setCursor(PXs[i] + 2, PYs[i] + 2);
    tft.print(lbl[i]);
  }
}

void plotPoint(const float v[3], float range, uint16_t col) {
  static const uint8_t ia[3] = { 0, 0, 1 }, ib[3] = { 1, 2, 2 };
  for (int i = 0; i < 3; i++) {
    int x = PXs[i] + PS / 2 + (int)(v[ia[i]] * (PS / 2 - 1) / range);
    int y = PYs[i] + PS / 2 - (int)(v[ib[i]] * (PS / 2 - 1) / range);
    if (x >= PXs[i] && x < PXs[i] + PS && y >= PYs[i] && y < PYs[i] + PS) tft.drawPixel(x, y, col);
  }
}

void tftTitle(const char *s, uint16_t col) { tftTxt(0, 2, 21, col, s); }

// ---------- OLED ----------
void oledBegin() {
  if (!oledOk) return;
  oled.clearDisplay();
  oled.setTextSize(1);
  oled.setTextColor(SSD1306_WHITE);
}
void oledLine(int row, const char *s) {
  if (!oledOk) return;
  oled.setCursor(0, row * 8);
  oled.print(s);
}
void oledEnd() {
  if (oledOk) oled.display();
}

// ---------- Обновление экранов ----------
void drawUI() {
  char b[48];
  if (state == ST_COLLECT) {
    int left = (int)((COLLECT_TIMEOUT - (millis() - tStart)) / 1000);
    if (left < 0) left = 0;
    snprintf(b, sizeof(b), "N %d", nPts);                tftTxt(68, 72, 10, ST77XX_WHITE, b);
    snprintf(b, sizeof(b), "COV %d/26", covBins);        tftTxt(68, 82, 10, covBins >= AUTO_MIN_COVER ? ST77XX_GREEN : ST77XX_YELLOW, b);
    snprintf(b, sizeof(b), "T %d s", left);              tftTxt(68, 92, 10, ST77XX_WHITE, b);
    tftTxt(68, 102, 10, COL_GRAY, "Rotate in");
    tftTxt(68, 112, 10, COL_GRAY, "all planes");
    tft.drawRect(68, 121, 58, 6, COL_GRAY);
    int w = (56 * covBins) / 26;
    tft.fillRect(69, 122, w, 4, covBins >= AUTO_MIN_COVER ? ST77XX_GREEN : ST77XX_YELLOW);
    tft.fillRect(69 + w, 122, 56 - w, 4, ST77XX_BLACK);

    oledBegin();
    snprintf(b, sizeof(b), "CALIBRATING %3d s", left);   oledLine(0, b);
    snprintf(b, sizeof(b), "Points %4d/%d", nPts, MAX_PTS); oledLine(1, b);
    snprintf(b, sizeof(b), "Cover  %2d/26", covBins);    oledLine(2, b);
    if (oledOk) {
      oled.drawRect(0, 28, 128, 10, SSD1306_WHITE);
      oled.fillRect(2, 30, (124 * covBins) / 26, 6, SSD1306_WHITE);
    }
    oledLine(5, "Rotate on all axes");
    oledLine(7, "Serial: q = cancel");
    oledEnd();
  } else if (state == ST_RESULT) {
    float s = spreadAfter;
    uint16_t col = s <= GOOD_SPREAD ? ST77XX_GREEN : (s <= 8 ? ST77XX_YELLOW : ST77XX_RED);
    tftTxt(68, 72, 10, ST77XX_WHITE, newMethod);
    snprintf(b, sizeof(b), "%.1f>%.1f%%", spreadBefore, spreadAfter);  tftTxt(68, 82, 10, col, b);
    snprintf(b, sizeof(b), "COV %d/26", covBins);        tftTxt(68, 92, 10, covBins >= GOOD_COVER ? ST77XX_WHITE : COL_ORNG, b);
    tftTxt(68, 102, 10, resultSaved ? ST77XX_GREEN : ST77XX_RED, resultSaved ? "SAVED" : "POOR");
    tftTxt(68, 112, 10, COL_GRAY, resultSaved ? "live soon" : "retrying..");

    oledBegin();
    snprintf(b, sizeof(b), "RESULT: %s", newMethod);     oledLine(0, b);
    snprintf(b, sizeof(b), "Before %5.1f %%", spreadBefore); oledLine(2, b);
    snprintf(b, sizeof(b), "After  %5.1f %%", spreadAfter);  oledLine(3, b);
    snprintf(b, sizeof(b), "Cover %d/26", covBins);      oledLine(4, b);
    oledLine(6, resultSaved ? "SAVED to flash" : "POOR: retrying...");
    oledEnd();
  } else {  // ST_LIVE
    snprintf(b, sizeof(b), "raw %.1f", rawNorm);         tftTxt(68, 72, 10, ST77XX_ORANGE, b);
    snprintf(b, sizeof(b), "cal %.1f", calNorm);         tftTxt(68, 82, 10, calValid(cal) ? ST77XX_GREEN : COL_GRAY, b);
    snprintf(b, sizeof(b), "hdg %.0f", heading);         tftTxt(68, 92, 10, ST77XX_CYAN, b);
    tftTxt(68, 102, 10, calValid(cal) ? ST77XX_GREEN : COL_ORNG, calValid(cal) ? "CAL OK" : "NO CAL");
    tftTxt(68, 112, 10, COL_GRAY, "Serial: c");

    oledBegin();
    oledLine(0, "MAG CALIBRATOR - LIVE");
    snprintf(b, sizeof(b), "|B| raw  %6.1f uT", rawNorm);  oledLine(2, b);
    snprintf(b, sizeof(b), "|B| cal  %6.1f uT", calNorm);  oledLine(3, b);
    snprintf(b, sizeof(b), "Heading  %5.1f deg", heading); oledLine(4, b);
    oledLine(5, calValid(cal) ? "Calibration: YES" : "Calibration: NO");
    oledLine(7, "Serial: c = recalib");
    oledEnd();
  }
}

void drawStaticScreen() {
  tft.fillScreen(ST77XX_BLACK);
  plotFrames();
  if (state == ST_COLLECT)      tftTitle("CALIBRATING...", ST77XX_YELLOW);
  else if (state == ST_RESULT)  tftTitle("RESULT", ST77XX_GREEN);
  else                          tftTitle("LIVE", ST77XX_CYAN);
}

// ---------- Переходы ----------
void enterLive() {
  state = ST_LIVE;
  tPlotClear = millis();
  drawStaticScreen();
  drawUI();
}

void enterCollect() {
  state = ST_COLLECT;
  nPts = 0;
  covBins = 0;
  for (int i = 0; i < 3; i++) { mn[i] = 1e9f; mx[i] = -1e9f; }
  tStart = millis();
  drawStaticScreen();
  drawUI();
}

void enterResult() {
  state = ST_RESULT;
  tResult = millis();
  covBins = coverageBins();
  computeCalibration();

  resultSaved = (strcmp(newMethod, "FAILED") != 0) && spreadAfter <= GOOD_SPREAD && covBins >= GOOD_COVER;
  if (resultSaved) {
    cal = newCal;
    saveCal();
  }
  drawStaticScreen();
  for (int k = 0; k < nPts; k++) {          // облако уже откалиброванным
    float o[3];
    calApply(newCal, pts[k], o);
    plotPoint(o, 70.0f, resultSaved ? ST77XX_GREEN : ST77XX_RED);
  }
  drawUI();
}

// ---------- Обработка выборок ----------
void onSample(const float v[3]) {
  rawNorm = sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
  float o[3];
  calApply(cal, v, o);
  calNorm = sqrtf(o[0] * o[0] + o[1] * o[1] + o[2] * o[2]);
  heading = atan2f(o[1], o[0]) * RAD_TO_DEG;
  if (heading < 0) heading += 360.0f;

#if SERIAL_PLOT
  static uint8_t dec = 0;
  if (++dec >= 4) {
    dec = 0;
    Serial.printf("Mx:%.2f,My:%.2f,Mz:%.2f,Cx:%.2f,Cy:%.2f,Cz:%.2f\n", v[0], v[1], v[2], o[0], o[1], o[2]);
  }
#endif

  if (state == ST_LIVE) {
    plotPoint(calValid(cal) ? o : v, 70.0f, calValid(cal) ? ST77XX_GREEN : ST77XX_ORANGE);
  } else if (state == ST_COLLECT) {
    if (rawNorm > MAX_FIELD_UT || nPts >= MAX_PTS) return;
    if (nPts > 0) {
      float d0 = v[0] - pts[nPts - 1][0], d1 = v[1] - pts[nPts - 1][1], d2 = v[2] - pts[nPts - 1][2];
      if (d0 * d0 + d1 * d1 + d2 * d2 < MIN_STEP_UT * MIN_STEP_UT) return;
    }
    for (int i = 0; i < 3; i++) {
      pts[nPts][i] = v[i];
      if (v[i] < mn[i]) mn[i] = v[i];
      if (v[i] > mx[i]) mx[i] = v[i];
    }
    nPts++;
    plotPoint(v, 100.0f, ST77XX_CYAN);
  }
}

void dumpCsv() {
  Serial.println("x,y,z");
  for (int k = 0; k < nPts; k++) Serial.printf("%.2f,%.2f,%.2f\n", pts[k][0], pts[k][1], pts[k][2]);
  Serial.printf("# %d points\n", nPts);
}

void fatal(const char *msg) {
  Serial.println(msg);
  tft.fillScreen(ST77XX_BLACK);
  tftTxt(0, 50, 21, ST77XX_RED, msg);
  oledBegin();
  oledLine(0, "ERROR");
  oledLine(2, msg);
  oledEnd();
  while (true) delay(1000);
}

// ---------- setup / loop ----------
void setup() {
  Serial.begin(115200);
  delay(500);

  // TFT (как в вашем скетче)
  SPI.begin(TFT_SCK, -1, TFT_MOSI, -1);
  tft.initR(TFT_TAB);
  tft.setRotation(0);
  tft.setTextWrap(false);
  tft.fillScreen(ST77XX_BLACK);

  // I²C: общая шина для MPU и OLED
  Wire.begin(SDA_PIN, SCL_PIN, 400000);
  oledOk = oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR, true, false);   // Wire уже запущен
  if (!oledOk) Serial.println("OLED: не найден по 0x3C (попробуйте 0x3D)");

  if (!initMpuBypass()) fatal("AK8963 not found");
  Serial.printf("ASA: %.3f %.3f %.3f\n", asa[0], asa[1], asa[2]);

  loadCal();
#if AUTO_START
  enterCollect();
#else
  if (calValid(cal)) enterLive(); else enterCollect();
#endif
}

void loop() {
  static uint32_t tUi = 0;
  uint32_t now = millis();

  float v[3];
  if (readMag(v)) onSample(v);

  // --- команды из Serial ---
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == 'c') enterCollect();
    else if (ch == 'q' && state == ST_COLLECT) enterLive();
    else if (ch == 'e') { eraseCal(); if (state == ST_LIVE) drawUI(); Serial.println("Calibration erased"); }
    else if (ch == 'd') dumpCsv();
  }

  // --- таймеры и автоматические переходы ---
  if (now - tUi >= 250) {
    tUi = now;
    if (state == ST_COLLECT) {
      covBins = coverageBins();
      bool full = nPts >= MAX_PTS;
      bool timeout = (now - tStart) > COLLECT_TIMEOUT;
      bool good = (nPts >= AUTO_MIN_PTS && covBins >= AUTO_MIN_COVER);
      if (full || good || timeout) {
        if (nPts >= 200) enterResult(); else enterCollect();   // мало точек - начать заново
        return;
      }
    } else if (state == ST_RESULT) {
      if (now - tResult > RESULT_SHOW_MS) {
        if (resultSaved) enterLive(); else enterCollect();
        return;
      }
    } else if (now - tPlotClear > 15000) {                    // LIVE: облако стираем каждые 15 с
      tPlotClear = now;
      plotFrames();
    }
    drawUI();
  }

  delay(3);
}

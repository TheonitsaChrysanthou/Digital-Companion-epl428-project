/*
  Digital Companion - LilyGO T-Beam Supreme  (sensor-only version)
  ------------------------------------------------------------------
  - Reads temperature / humidity / pressure from the on-board BME280
  - Logs a sample every 5 min into a data set in flash (/weather.csv)
  - Trains an ARIMA(p,1,q) model ON THE DEVICE from that data set
    (order chosen by AIC, Hannan-Rissanen estimation) and forecasts
    the temperature 12 steps (= 60 min) ahead
  - Forecast -> HOT / COLD / NORMAL -> matching 2-frame XBM animation
  - HELLO animation at power-on until the first prediction is ready
  - 5 min without motion -> SLEEP animation. Shake -> weather again.
    Sampling / training / prediction continue while asleep.

  Folders expected next to this file (each with 1.xbm and 2.xbm):
    images/HELLO  images/HOT  images/COLD  images/NORMAL  images/SLEEP
*/

#define XPOWERS_CHIP_AXP2101
#include <Arduino.h>
#include <Wire.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <XPowersLib.h>
#include <Adafruit_BME280.h>
#include <U8g2lib.h>
#include "SensorQMI8658.hpp"
#include "model.h"

// ======================= USER SETTINGS =======================
const float HOT_C  = 30.0f;          // predicted temp >= HOT_C  -> HOT
const float COLD_C = 12.0f;          // predicted temp <= COLD_C -> COLD
const float TEMP_OFFSET_C = -1.5f;   // BME280 self-heating correction (calibrate!)

const unsigned long FRAME_DELAY        = 500;                   // ms per animation frame
const unsigned long STILL_BEFORE_SLEEP = 5UL * 60UL * 1000UL;   // 5 min without motion
const unsigned long SAMPLE_EVERY       = 5UL * 60UL * 1000UL;   // data set spacing
const unsigned long MIN_HELLO_MS       = 2500;

const int HORIZON  = 12;             // 12 samples x 5 min = 60 min ahead
const int MIN_ROWS = 48;             // 4 h of data before ARIMA is used

const float STILL_DELTA_G = 0.06f;   // change bigger than this = "moved"
const float WAKE_DELTA_G  = 0.35f;   // spike counted as part of a shake
const int   WAKE_HITS     = 3;       // spikes within 1 s needed to wake up
// =============================================================

#define OLED_SDA 17
#define OLED_SCL 18
#define PMU_SDA  42
#define PMU_SCL  41

U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);
XPowersAXP2101 PMU;
Adafruit_BME280 bme;
SensorQMI8658 qmi;
Preferences prefs;

// ---------------------------------------------------------------
//  XBM images (each file uses the same names, so wrap every one in
//  a namespace and capture / remove the width + height macros)
// ---------------------------------------------------------------
#define CAPTURE(P) const uint8_t* bits = P##bits; const int w = P##width; const int h = P##height;

namespace hello1  {
#include "images/HELLO/1.xbm"
CAPTURE(_1_)
}
#undef _1_width
#undef _1_height
namespace hello2  {
#include "images/HELLO/2.xbm"
CAPTURE(_2_)
}
#undef _2_width
#undef _2_height
namespace hot1    {
#include "images/HOT/1.xbm"
CAPTURE(_1_)
}
#undef _1_width
#undef _1_height
namespace hot2    {
#include "images/HOT/2.xbm"
CAPTURE(_2_)
}
#undef _2_width
#undef _2_height
namespace cold1   {
#include "images/COLD/1.xbm"
CAPTURE(_1_)
}
#undef _1_width
#undef _1_height
namespace cold2   {
#include "images/COLD/2.xbm"
CAPTURE(_2_)
}
#undef _2_width
#undef _2_height
namespace normal1 {
#include "images/NORMAL/1.xbm"
CAPTURE(_1_)
}
#undef _1_width
#undef _1_height
namespace normal2 {
#include "images/NORMAL/2.xbm"
CAPTURE(_2_)
}
#undef _2_width
#undef _2_height
namespace sleep1  {
#include "images/SLEEP/1.xbm"
CAPTURE(_1_)
}
#undef _1_width
#undef _1_height
namespace sleep2  {
#include "images/SLEEP/2.xbm"
CAPTURE(_2_)
}
#undef _2_width
#undef _2_height

// All XBM images share the same size, so it is read once from the first file
const int IMG_W = hello1::w;
const int IMG_H = hello1::h;

struct Anim { const uint8_t* f[2]; };            // the two frames of one animation

const Anim ANIM_HELLO  = {{ hello1::bits,  hello2::bits  }};
const Anim ANIM_HOT    = {{ hot1::bits,    hot2::bits    }};
const Anim ANIM_COLD   = {{ cold1::bits,   cold2::bits   }};
const Anim ANIM_NORMAL = {{ normal1::bits, normal2::bits }};
const Anim ANIM_SLEEP  = {{ sleep1::bits,  sleep2::bits  }};

// ---------------------------------------------------------------
//  State
// ---------------------------------------------------------------
enum Screen   { SCR_HELLO, SCR_WEATHER, SCR_SLEEP };
enum Category { CAT_NORMAL, CAT_HOT, CAT_COLD };

Screen   screen = SCR_HELLO;
Category category = CAT_NORMAL;
bool     havePrediction = false, haveIMU = false, haveBME = false, usedArima = false;
int      frameIdx = 0;
uint32_t lastFrameTime = 0, lastMotion = 0, lastSample = 0;
uint16_t session = 0;
float    curT = 20, curH = 50, curP = 1013, predictedNext = 20;

// ---------------------------------------------------------------
//  Display
// ---------------------------------------------------------------
void render() {
  const Anim* a = &ANIM_HELLO;
  if (screen == SCR_SLEEP) a = &ANIM_SLEEP;
  else if (screen == SCR_WEATHER)
    a = (category == CAT_HOT) ? &ANIM_HOT : (category == CAT_COLD) ? &ANIM_COLD : &ANIM_NORMAL;
  u8g2.clearBuffer();
  u8g2.drawXBMP((128 - IMG_W) / 2, (64 - IMG_H) / 2, IMG_W, IMG_H, a->f[frameIdx]);
  u8g2.sendBuffer();
}

void animTick() {                       // non-blocking frame timer
  uint32_t now = millis();
  if (now - lastFrameTime < FRAME_DELAY) return;
  lastFrameTime = now;
  frameIdx ^= 1;
  render();
}

// ---------------------------------------------------------------
//  Sensor
// ---------------------------------------------------------------
TwoWire* busWith(uint8_t addr) {
  TwoWire* buses[2] = {&Wire, &Wire1};
  for (auto b : buses) { b->beginTransmission(addr); if (b->endTransmission() == 0) return b; }
  return nullptr;
}

void readBME() {
  if (!haveBME) return;
  bme.takeForcedMeasurement();
  curT = bme.readTemperature() + TEMP_OFFSET_C;
  curH = bme.readHumidity();
  curP = bme.readPressure() / 100.0f;
}

// ---------------------------------------------------------------
//  Data set: in-memory series (last MAXN samples) + CSV in flash
// ---------------------------------------------------------------
const int MAXN = 720;                    // 60 h of history used for training
double   xs[MAXN];                       // temperature
uint16_t ss[MAXN];                       // session (power-on) id of each sample
int      nx = 0;

void initCSV() {
  if (!LittleFS.exists("/weather.csv")) {
    File f = LittleFS.open("/weather.csv", FILE_WRITE);
    if (f) { f.println("session,temp_c,hum_pct,pres_hpa"); f.close(); }
  }
}

void pushSample(double t, uint16_t s) {
  if (nx == MAXN) { memmove(xs, xs + 1, (MAXN - 1) * sizeof(double)); memmove(ss, ss + 1, (MAXN - 1) * sizeof(uint16_t)); nx--; }
  xs[nx] = t; ss[nx] = s; nx++;
}

void logSample() {                       // append to flash + memory
  File f = LittleFS.open("/weather.csv", FILE_APPEND);
  if (f) {
    f.printf("%u,%.2f,%.2f,%.2f\n", session, curT, curH, curP);
    size_t sz = f.size(); f.close();
    if (sz > 150000) {                   // rotate so flash never fills up
      LittleFS.remove("/weather_old.csv");
      LittleFS.rename("/weather.csv", "/weather_old.csv");
      initCSV();
    }
  }
  pushSample(curT, session);
}

struct Row { uint16_t s; float t; };
void loadDataset() {                     // keep the newest MAXN rows of old+current file
  static Row ring[MAXN];
  long total = 0;
  for (const char* path : {"/weather_old.csv", "/weather.csv"}) {
    if (!LittleFS.exists(path)) continue;
    File f = LittleFS.open(path, FILE_READ);
    if (!f) continue;
    while (f.available()) {
      String line = f.readStringUntil('\n');
      unsigned s; float t;
      if (sscanf(line.c_str(), "%u,%f", &s, &t) == 2) { ring[total % MAXN] = {(uint16_t)s, t}; total++; }
    }
    f.close();
  }
  nx = (total < MAXN) ? (int)total : MAXN;
  long start = total - nx;
  for (int i = 0; i < nx; i++) { Row r = ring[(start + i) % MAXN]; xs[i] = r.t; ss[i] = r.s; }
  Serial.printf("Data set: %d samples loaded\n", nx);
}

// ---------------------------------------------------------------
//  ARIMA(p,1,q)  -  Hannan-Rissanen estimation, order picked by AIC
// ---------------------------------------------------------------
const int MAXK = 6, LONG_AR = 6, T0 = LONG_AR + 3;
double zs[MAXN];    // differenced, mean-removed series (0 across a power-off gap)
double es[MAXN];    // residuals of the long AR (step 1)
double rs[MAXN];    // residuals of the fitted ARMA
int    mz = 0;
double mu = 0;      // mean of the differences (drift)

Model bestModel;

bool gaussSolve(double A[MAXK][MAXK + 1], int k, double* out) {
  for (int c = 0; c < k; c++) {
    int piv = c;
    for (int r = c + 1; r < k; r++) if (fabs(A[r][c]) > fabs(A[piv][c])) piv = r;
    if (fabs(A[piv][c]) < 1e-12) return false;
    if (piv != c) for (int j = 0; j <= k; j++) { double t = A[c][j]; A[c][j] = A[piv][j]; A[piv][j] = t; }
    for (int r = 0; r < k; r++) if (r != c) {
      double m = A[r][c] / A[c][c];
      for (int j = c; j <= k; j++) A[r][j] -= m * A[c][j];
    }
  }
  for (int i = 0; i < k; i++) out[i] = A[i][k] / A[i][i];
  return true;
}

bool prepareSeries() {
  if (nx < MIN_ROWS) return false;
  mz = nx - 1;                                   // d = 1 -> first differences
  double s = 0; int n = 0;
  for (int i = 0; i < mz; i++) {
    zs[i] = xs[i + 1] - xs[i];
    if (ss[i] == ss[i + 1]) { s += zs[i]; n++; }
  }
  mu = n ? s / n : 0;
  for (int i = 0; i < mz; i++) zs[i] = (ss[i] == ss[i + 1]) ? zs[i] - mu : 0;   // gap -> 0

  // Step 1: long AR(6) to estimate innovations (needed for the MA part)
  double A[MAXK][MAXK + 1] = {{0}};
  for (int t = LONG_AR; t < mz; t++)
    for (int a = 0; a < LONG_AR; a++) {
      for (int b = 0; b < LONG_AR; b++) A[a][b] += zs[t - 1 - a] * zs[t - 1 - b];
      A[a][LONG_AR] += zs[t - 1 - a] * zs[t];
    }
  for (int a = 0; a < LONG_AR; a++) A[a][a] += 1e-6;
  double c[MAXK];
  for (int t = 0; t < mz; t++) es[t] = 0;
  if (!gaussSolve(A, LONG_AR, c)) return true;
  for (int t = LONG_AR; t < mz; t++) {
    double pr = 0;
    for (int a = 0; a < LONG_AR; a++) pr += c[a] * zs[t - 1 - a];
    es[t] = zs[t] - pr;
  }
  return true;
}

bool fitArma(int p, int q, Model& m) {
  int k = p + q;
  double A[MAXK][MAXK + 1] = {{0}};
  for (int t = T0; t < mz; t++) {
    double f[MAXK];
    for (int i = 0; i < p; i++) f[i] = zs[t - 1 - i];
    for (int j = 0; j < q; j++) f[p + j] = es[t - 1 - j];
    for (int a = 0; a < k; a++) {
      for (int b = 0; b < k; b++) A[a][b] += f[a] * f[b];
      A[a][k] += f[a] * zs[t];
    }
  }
  for (int a = 0; a < k; a++) A[a][a] += 1e-6;
  double c[MAXK];
  if (!gaussSolve(A, k, c)) return false;
  m.p = p; m.q = q;
  for (int i = 0; i < p; i++) m.phi[i] = c[i];
  for (int j = 0; j < q; j++) m.theta[j] = c[p + j];

  double sse = 0; int cnt = 0;
  for (int t = 0; t < mz; t++) {
    if (t < T0) { rs[t] = es[t]; continue; }
    double pr = 0;
    for (int i = 0; i < p; i++) pr += m.phi[i] * zs[t - 1 - i];
    for (int j = 0; j < q; j++) pr += m.theta[j] * rs[t - 1 - j];
    rs[t] = zs[t] - pr;
    sse += rs[t] * rs[t]; cnt++;
  }
  if (cnt < 10) return false;
  m.sigma2 = sse / cnt;
  m.aic = cnt * log(m.sigma2 + 1e-12) + 2.0 * (k + 1);
  return true;
}

// lag helpers: values from before the current power-on session count as 0
inline double zLag(int idx) { return (idx >= 0 && ss[idx + 1] == ss[nx - 1]) ? zs[idx] : 0; }
inline double rLag(int idx) { return (idx >= 0 && ss[idx + 1] == ss[nx - 1]) ? rs[idx] : 0; }

Category classify(float t) {
  float hot  = (category == CAT_HOT)  ? HOT_C - 1.0f  : HOT_C;     // 1 degree hysteresis
  float cold = (category == CAT_COLD) ? COLD_C + 1.0f : COLD_C;
  if (t >= hot)  return CAT_HOT;
  if (t <= cold) return CAT_COLD;
  return CAT_NORMAL;
}

// Train on everything collected so far and forecast HORIZON steps ahead.
void trainAndPredict() {
  usedArima = false;
  predictedNext = curT;                          // fallback: "persistence"

  if (prepareSeries()) {
    Model best; bool ok = false;
    for (int p = 1; p <= 3; p++)                 // grid search, d fixed to 1
      for (int q = 0; q <= 1; q++) {
        Model m;
        if (fitArma(p, q, m) && m.aic < best.aic) { best = m; ok = true; }
      }
    if (ok && fitArma(best.p, best.q, best)) {   // refit so rs[] belongs to the winner
      bestModel = best;
      double zf[HORIZON], level = xs[nx - 1];
      for (int s = 0; s < HORIZON; s++) {
        double zh = 0;
        for (int i = 0; i < best.p; i++) { int idx = s - 1 - i; zh += best.phi[i] * (idx >= 0 ? zf[idx] : zLag(mz + idx)); }
        for (int j = 0; j < best.q; j++) { int idx = s - 1 - j; zh += best.theta[j] * (idx >= 0 ? 0.0 : rLag(mz + idx)); }
        zf[s] = zh;
        level += zh + mu;
      }
      double change = constrain(level - xs[nx - 1], -8.0, 8.0);
      predictedNext = curT + (float)change;      // apply to the live reading
      usedArima = true;
      double sseP = 0; int cnt = 0;
      for (int t = T0; t < mz; t++) { double y = zs[t] + mu; sseP += y * y; cnt++; }
      Serial.printf("ARIMA(%d,1,%d) AIC=%.1f RMSE=%.4f (persistence %.4f)\n",
                    best.p, best.q, best.aic, sqrt(best.sigma2), sqrt(sseP / cnt));
    }
  }
  Serial.printf("Now %.2f C -> +1h %.2f C  [%s]\n", curT, predictedNext, usedArima ? "ARIMA" : "persistence");
  category = classify(predictedNext);
  havePrediction = true;
}

// ---------------------------------------------------------------
//  Motion
// ---------------------------------------------------------------
float px = 0, py = 0, pz = 1;
uint32_t firstHit = 0, lastHitMs = 0; int hits = 0;

bool pollIMU(uint32_t now) {                     // true when the device was shaken
  if (!haveIMU || !qmi.getDataReady()) return false;
  float x, y, z;
  if (!qmi.getAccelerometer(x, y, z)) return false;
  if (sqrtf(x * x + y * y + z * z) > 5) { x /= 9.80665f; y /= 9.80665f; z /= 9.80665f; }  // m/s^2 -> g
  float d = sqrtf((x - px) * (x - px) + (y - py) * (y - py) + (z - pz) * (z - pz));
  px = x; py = y; pz = z;
  if (d > STILL_DELTA_G) lastMotion = now;
  if (d > WAKE_DELTA_G && now - lastHitMs > 60) {
    lastHitMs = now;
    if (now - firstHit > 1000) { firstHit = now; hits = 0; }
    if (++hits >= WAKE_HITS) { hits = 0; return true; }
  }
  return false;
}

// ---------------------------------------------------------------
// Type  dump  in the serial monitor (or run save_dataset.py) to print the data set
void dumpDataset() {
  Serial.println("===BEGIN weather.csv===");
  Serial.println("session,temp_c,hum_pct,pres_hpa");
  for (const char* path : {"/weather_old.csv", "/weather.csv"}) {
    if (!LittleFS.exists(path)) continue;
    File f = LittleFS.open(path, FILE_READ);
    if (!f) continue;
    while (f.available()) {
      String line = f.readStringUntil('\n');
      line.trim();
      if (line.length() && !line.startsWith("session")) Serial.println(line);
    }
    f.close();
  }
  Serial.println("===END===");
}

void handleSerial() {
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n');
  cmd.trim(); cmd.toLowerCase();
  if (cmd == "dump") dumpDataset();
}

void setup() {
  Serial.begin(115200);

  Wire1.begin(PMU_SDA, PMU_SCL);
  if (PMU.begin(Wire1, AXP2101_SLAVE_ADDRESS, PMU_SDA, PMU_SCL)) {   // power the sensor rails
    PMU.setALDO1Voltage(3300); PMU.enableALDO1();
    PMU.setALDO2Voltage(3300); PMU.enableALDO2();
    PMU.setALDO3Voltage(3300); PMU.enableALDO3();
    PMU.setALDO4Voltage(3300); PMU.enableALDO4();
    delay(100);
  }
  Wire.begin(OLED_SDA, OLED_SCL);
  u8g2.begin();
  screen = SCR_HELLO; render();                  // HELLO starts immediately
  uint32_t t0 = millis();

  LittleFS.begin(true);
  prefs.begin("companion", false);
  session = prefs.getUShort("sess", 0) + 1;
  prefs.putUShort("sess", session);

  for (uint8_t a : {0x77, 0x76}) {
    TwoWire* bus = busWith(a);
    if (bus && bme.begin(a, bus)) { haveBME = true; break; }
  }
  if (haveBME) bme.setSampling(Adafruit_BME280::MODE_FORCED, Adafruit_BME280::SAMPLING_X2,
                               Adafruit_BME280::SAMPLING_X4, Adafruit_BME280::SAMPLING_X2,
                               Adafruit_BME280::FILTER_OFF);
  else Serial.println("BME280 not found!");

  for (uint8_t a : {0x6B, 0x6A}) {
    TwoWire* bus = busWith(a);
    if (bus && qmi.begin(*bus, a, -1, -1)) { haveIMU = true; break; }
  }
  if (haveIMU) {
    qmi.configAccelerometer(SensorQMI8658::ACC_RANGE_8G, SensorQMI8658::ACC_ODR_125Hz, SensorQMI8658::LPF_MODE_0);
    qmi.enableAccelerometer();
  } else Serial.println("QMI8658 not found - sleep mode disabled");

  initCSV();
  loadDataset();                                 // everything collected in earlier runs
  readBME();
  logSample();                                   // first sample of this session
  lastSample = millis();
  trainAndPredict();                             // first prediction

  while (millis() - t0 < MIN_HELLO_MS) { animTick(); delay(20); }
  screen = SCR_WEATHER; frameIdx = 0; lastMotion = millis(); render();
}

void loop() {
  uint32_t now = millis();
  bool shaken = pollIMU(now);
  handleSerial();

  // Sampling, training and prediction continue in every screen state
  if (now - lastSample >= SAMPLE_EVERY) {
    lastSample = now;
    readBME();
    logSample();
    trainAndPredict();
    if (screen == SCR_WEATHER) render();         // category may have changed
  }

  if (screen == SCR_WEATHER && haveIMU && now - lastMotion >= STILL_BEFORE_SLEEP) {
    screen = SCR_SLEEP; u8g2.setContrast(20); frameIdx = 0; render();
  } else if (screen == SCR_SLEEP && shaken) {
    screen = SCR_WEATHER; u8g2.setContrast(255); lastMotion = now; frameIdx = 0; render();
  }

  animTick();
  delay(10);
}

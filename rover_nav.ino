/*
  ROVER NAVIGATION — 4WD, BLE beacons A/B/C/D in a 120 cm square
  ----------------------------------------------------------------
  How it works (step and correct):
    1. Stop, scan BLE for ~1 s, turn each beacon's RSSI into a distance.
    2. Trilaterate a position from the beacons heard (needs 3 or 4).
    3. Blend that fix with where odometry says the rover should be.
    4. Turn toward the next waypoint (gyro), drive a short step, repeat.

  Square layout (top view, cm):   D(0,120) ------ C(120,120)
                                  A(0,0)   ------ B(120,0)
  Heading 0 deg = facing +x (toward the B side), counter-clockwise positive.

  START-UP: place the rover facing the B-C side (+x) and keep it still
  for ~2 s after power-on while the gyro calibrates. If you pick the
  rover up and move it, type "zero" after setting it down facing +x.

  Serial Monitor (115200), type a command and press Enter:
    cw | ccw | diag ac | diag bd | go a|b|c|d | xy 60 40 | stop
    scan   print RSSI, distances and position, no movement
    fp X Y add a fingerprint at X,Y (cm); fplist prints the table
    zero   set heading to 0 (rover facing +x)
    test   drive straight 2 s; measure the distance to get the speed

  Libraries: "Adafruit VL53L0X" (+ BusIO) for the ToF sensor.
  Tools > Partition Scheme > "Huge APP (3MB No OTA/1MB SPIFFS)".
  Folder name must match the file name (rover_nav).
*/

// ============ FEATURE SWITCHES ============
#define USE_TOF     1   // 1 = ToF on pins 21/22 (same bus as the MPU6050)
#define USE_TOF2    0   // 1 = second ToF on its own bus (SDA 4, SCL 23)
#define USE_ESPNOW  1   // 1 = send position to the gateway
#define ESPNOW_CH   11  // Wi-Fi channel shared with the gateway
#define AUTO_DEMO   0   // 1 = run a counter-clockwise lap 5 s after boot
#define USE_FINGERPRINT 1  // 1 = locate by matching RSSI to the measured map (fpTable), 0 = trilateration only
#define MAX_FP      40  // max rows in the fingerprint table

#include <Wire.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_now.h>
#include <BLEDevice.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#if USE_TOF || USE_TOF2
  #include <Adafruit_VL53L0X.h>
#endif

// ============ CALIBRATION (your measured values) ============
// Measured with the rover board 120 cm from each beacon, beacons 30 cm above the floor.
// Keep all four beacons (and ideally the rover's ESP32) at about that height.
const float RSSI_REF[4] = { -80.8f, -77.7f, -81.3f, -73.3f };  // A, B, C, D at REF_CM
const float REF_CM      = 120.0f;  // distance the readings above were taken at
const float PATH_N     = 2.5f;     // path-loss exponent (2.0 to 3.0 indoors)
const float SIDE_CM    = 120.0f;   // square side
const float WP_INSET_CM = 15.0f;   // waypoints sit this far inside each corner
const float BX[4] = { 0, SIDE_CM, SIDE_CM, 0 };
const float BY[4] = { 0, 0, SIDE_CM, SIDE_CM };

// ============ MOTION TUNING ============
const int   DRIVE_PWM = 200, SLOW_PWM = 150, TURN_PWM = 200, MIN_PWM = 110;
const int   RAMP_STEP = 15;
const float SPEED_DRIVE_CMPS = 41.0f;  // measure with "test", then update
const float SPEED_SLOW_CMPS  = 25.0f;
const float STEP_CM       = 25.0f;     // distance per drive step
const float ARRIVE_CM     = 25.0f;     // BLE is noisy, don't expect better
const float TURN_START_DEG = 15.0f, TURN_TOL_DEG = 5.0f;
const float HOLD_KP       = 4.0f;      // straight-line correction, PWM per degree
const float FUSE_ALPHA    = 0.5f;      // 1 = trust BLE only, 0 = odometry only
const float LEFT_TRIM = 1.00f, RIGHT_TRIM = 1.00f;  // slow down the faster side, e.g. 0.92
const int   LEFT_SIGN = 1, RIGHT_SIGN = 1;  // set -1 if a side runs backwards
const float GYRO_SCALE = 1.0f;              // real turn / reported turn (e.g. 0.8 if it turns too little)
const float GYRO_SIGN = 1.0f;               // set -1 if turns go the wrong way
const uint16_t OBSTACLE_MM = 100;           // stop if something is closer than this
const float SQUARE_LEG_CM = 60.0f;         // side length driven by the "sq" command
const int   MAX_STEPS_PER_WP = 12;          // give up on a waypoint after this many steps

// ============ PINS ============
// Left driver : front-left = channel A, rear-left = channel B
const int L_EN[2] = {13, 25}, L_IN1[2] = {12, 27}, L_IN2[2] = {14, 26};
// Right driver: front-right = channel A, rear-right = channel B
const int R_EN[2] = {32, 18}, R_IN1[2] = {33, 17}, R_IN2[2] = {16, 19};
// I2C: MPU6050 + ToF on 21/22.  Optional second ToF on Wire1.
#define SDA_PIN 21
#define SCL_PIN 22
#define SDA2_PIN 4
#define SCL2_PIN 23
#define MPU_ADDR 0x68

const float RAD2DEG = 57.2957795f, DEG2RAD = 0.0174532925f;

// ============ STATE ============
float px = SIDE_CM / 2, py = SIDE_CM / 2;   // position estimate (cm)
bool  havePos = false;
float headingDeg = 0, gyroBias = 0;
bool  imuOK = false;
uint32_t lastImuUs = 0;
int   curL = 0, curR = 0;
uint8_t beaconsSeen = 0;

struct Wp { float x, y; };
Wp  wps[8];
int routeLen = 0, routeIdx = 0, stepsAtWp = 0, missed = 0;
bool running = false;

// ============ SMALL HELPERS ============
float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
float wrap180(float a) { while (a > 180) a -= 360; while (a < -180) a += 360; return a; }

// ============ MOTORS ============
void setSide(const int en[2], const int in1[2], const int in2[2], int pwm) {
  for (int k = 0; k < 2; k++) {
    if (pwm > 0)      { digitalWrite(in1[k], HIGH); digitalWrite(in2[k], LOW); }
    else if (pwm < 0) { digitalWrite(in1[k], LOW);  digitalWrite(in2[k], HIGH); }
    else              { digitalWrite(in1[k], LOW);  digitalWrite(in2[k], LOW); }
    analogWrite(en[k], abs(pwm));
  }
}
void applyMotors(int l, int r) {
  curL = l; curR = r;
  setSide(L_EN, L_IN1, L_IN2, (int)(l * LEFT_TRIM) * LEFT_SIGN);
  setSide(R_EN, R_IN1, R_IN2, (int)(r * RIGHT_TRIM) * RIGHT_SIGN);
}
void stopNow() { applyMotors(0, 0); }
int stepToward(int c, int t) {
  if (t != 0 && abs(c) < MIN_PWM) c = (t > 0 ? MIN_PWM : -MIN_PWM);  // get past stall
  if (c < t) return min(c + RAMP_STEP, t);
  if (c > t) return max(c - RAMP_STEP, t);
  return c;
}
void rampMotors(int tl, int tr) { applyMotors(stepToward(curL, tl), stepToward(curR, tr)); }

// ============ MPU6050 (gyro Z only, raw I2C) ============
// Gyro range +-500 dps -> 65.5 LSB per deg/s
#define GYRO_LSB 65.5f

void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg); Wire.write(val);
  Wire.endTransmission();
}

bool imuInit() {   // Wire.begin() is already called in setup()
  Wire.setClock(400000);
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x75);                                   // WHO_AM_I
  if (Wire.endTransmission(false) != 0) return false;
  Wire.requestFrom((int)MPU_ADDR, 1);
  if (!Wire.available()) return false;
  uint8_t who = Wire.read();
  Serial.printf("MPU WHO_AM_I = 0x%02X\n", who);
  // Accept real MPU6050 and common clones (6500/9250 etc.)
  if (who != 0x68 && who != 0x70 && who != 0x71 && who != 0x72 && who != 0x73 && who != 0x98) return false;
  mpuWrite(0x6B, 0x00);  delay(100);   // wake up
  mpuWrite(0x1A, 0x03);                // DLPF ~44 Hz
  mpuWrite(0x1B, 0x08);                // gyro +-500 dps
  return true;
}

bool readGyroZ(float &dps) {           // raw rate in deg/s, no bias removed
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x47);                    // GYRO_ZOUT_H
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, 2) != 2) return false;
  int16_t raw = (int16_t)((Wire.read() << 8) | Wire.read());
  dps = raw / GYRO_LSB;
  return true;
}

void calibrateGyro() {
  float sum = 0, v; int n = 0;
  for (int i = 0; i < 400; i++) {
    if (readGyroZ(v)) { sum += v; n++; }
    delay(5);
  }
  gyroBias = n ? sum / n : 0;
  Serial.printf("Gyro bias = %.3f dps (%d samples)\n", gyroBias, n);
}

void updateHeading() {
  uint32_t now = micros();
  float dt = (now - lastImuUs) * 1e-6f;
  lastImuUs = now;
  float v;
  if (dt <= 0 || dt > 0.5f || !readGyroZ(v)) return;
  float rate = v - gyroBias;
  if (fabsf(rate) < 0.15f) rate = 0;   // dead-band against drift
  headingDeg = wrap180(headingDeg + GYRO_SIGN * GYRO_SCALE * rate * dt);
}

// ============ ToF (obstacle sensors) ============
#if USE_TOF
Adafruit_VL53L0X tof1;
bool tof1OK = false;
#endif
#if USE_TOF2
Adafruit_VL53L0X tof2;
bool tof2OK = false;
#endif

uint16_t tofMinMM() {                  // smallest distance seen (mm); 8190 = nothing
  static uint32_t last = 0;
  static uint16_t cached = 8190;
  if (millis() - last < 60) return cached;
  last = millis();
  uint16_t best = 8190;
#if USE_TOF
  if (tof1OK) {
    VL53L0X_RangingMeasurementData_t m;
    tof1.rangingTest(&m, false);
    if (m.RangeStatus != 4 && m.RangeMilliMeter < best) best = m.RangeMilliMeter;
  }
#endif
#if USE_TOF2
  if (tof2OK) {
    VL53L0X_RangingMeasurementData_t m;
    tof2.rangingTest(&m, false);
    if (m.RangeStatus != 4 && m.RangeMilliMeter < best) best = m.RangeMilliMeter;
  }
#endif
  cached = best;
  return best;
}

// ============ ESP-NOW (position to gateway) ============
#if USE_ESPNOW
struct PosMsg { char tag[4]; float x, y, h; uint8_t beacons; uint8_t wp; };
uint8_t BCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
void sendMsg(const char* tag) {
  PosMsg m; memset(&m, 0, sizeof m);
  strncpy(m.tag, tag, 3);
  m.x = px; m.y = py; m.h = headingDeg; m.beacons = beaconsSeen; m.wp = routeIdx;
  esp_now_send(BCAST, (uint8_t*)&m, sizeof m);
}
#else
void sendMsg(const char*) {}
#endif

// ============ BLE SCAN ============
volatile long rssiSum[4];
volatile int  rssiCnt[4];
BLEScan* pScan;

class BeaconCB : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice d) override {
    if (!d.haveName()) return;
    String n = String(d.getName().c_str());
    int i = -1;
    if (n.length() == 8 && n.startsWith("BEACON_")) i = n[7] - 'A';
    else if (n.length() == 8 && n.endsWith("_BEACON")) i = n[0] - 'A';
    if (i >= 0 && i < 4) { rssiSum[i] += d.getRSSI(); rssiCnt[i]++; }
  }
};

// Least-squares position from distances (cm) to the beacons that were heard.
bool trilaterate(const float d[4], const bool seen[4], float &x, float &y) {
  int ref = -1;
  for (int i = 0; i < 4; i++) if (seen[i] && (ref < 0 || d[i] < d[ref])) ref = i;  // closest beacon
  if (ref < 0) return false;
  double a00 = 0, a01 = 0, a11 = 0, b0 = 0, b1 = 0; int rows = 0;
  for (int i = 0; i < 4; i++) {
    if (!seen[i] || i == ref) continue;
    double ax = 2.0 * (BX[ref] - BX[i]), ay = 2.0 * (BY[ref] - BY[i]);
    double b = (double)d[i] * d[i] - (double)d[ref] * d[ref]
             - (double)BX[i] * BX[i] - (double)BY[i] * BY[i]
             + (double)BX[ref] * BX[ref] + (double)BY[ref] * BY[ref];
    a00 += ax * ax; a01 += ax * ay; a11 += ay * ay; b0 += ax * b; b1 += ay * b; rows++;
  }
  double det = a00 * a11 - a01 * a01;
  if (rows < 2 || fabs(det) < 1e-3) return false;
  x = (float)((b0 * a11 - b1 * a01) / det);
  y = (float)((a00 * b1 - a01 * b0) / det);
  return true;
}

// ============ FINGERPRINT MAP ============
// BLE antennas are not omnidirectional, so RSSI does not follow distance well.
// Instead we measure RSSI at known spots and match live readings to the closest spots.
// Each row: x, y (cm), then average RSSI of A, B, C, D measured there.
// Add rows with the serial command "fp X Y" (rover at X,Y, facing +x), then paste the printed line here.
struct FpRow { float x, y, r[4]; };
FpRow fpTable[MAX_FP] = {
  {  15,  15, { -58.8f, -76.8f, -72.6f, -70.2f } },
  {  15,  45, { -65.4f, -74.8f, -68.6f, -69.7f } },
  {  15,  75, { -69.0f, -70.1f, -78.0f, -66.8f } },
  {  15, 105, { -80.7f, -67.9f, -68.6f, -60.8f } },
  {  45,  15, { -66.4f, -70.5f, -73.9f, -74.9f } },
  {  45,  45, { -67.1f, -67.6f, -66.6f, -77.8f } },
  {  45,  75, { -74.3f, -67.9f, -65.6f, -76.7f } },
  {  45, 105, { -74.3f, -72.2f, -67.2f, -63.2f } },
  {  75,  15, { -73.7f, -66.1f, -80.3f, -75.9f } },
  {  75,  45, { -75.7f, -70.2f, -70.2f, -68.2f } },
  {  75,  75, { -72.6f, -74.3f, -67.0f, -67.6f } },
  {  75, 105, { -72.9f, -81.9f, -66.5f, -71.5f } },
  { 105,  15, { -77.9f, -63.4f, -71.4f, -72.6f } },
  { 105,  45, { -70.9f, -74.7f, -72.6f, -76.7f } },
  { 105,  75, { -73.7f, -76.0f, -65.4f, -72.3f } },
  { 105, 105, { -79.8f, -73.2f, -56.1f, -69.7f } },
  {  60,  60, { -66.4f, -72.2f, -67.7f, -68.7f } },
  {  30,  30, { -56.2f, -75.8f, -72.4f, -70.0f } },
  {  90,  30, { -79.1f, -67.6f, -69.6f, -76.8f } },
  {  90,  90, { -70.9f, -76.7f, -58.2f, -78.1f } },
  {  30,  90, { -80.8f, -75.6f, -78.0f, -56.1f } },
  // added from the 5 test points (average of 3 scans each)
  {  50,  20, { -70.4f, -69.7f, -77.6f, -74.4f } },   // avg of 3-scan row and later scan
  { 100,  60, { -76.2f, -79.2f, -75.6f, -73.6f } },
  {  60, 100, { -72.5f, -69.4f, -67.2f, -61.9f } },
  {  20,  60, { -70.2f, -67.9f, -72.5f, -68.9f } },   // avg of 3-scan row and later scan
  {  60,  45, { -72.4f, -67.4f, -70.3f, -73.6f } },
};
int fpCount = 26;   // number of rows above

// One 1-second scan -> average RSSI per beacon. Returns how many beacons were heard.
int scanOnce(float avg[4], bool seen[4]) {
  for (int i = 0; i < 4; i++) { rssiSum[i] = 0; rssiCnt[i] = 0; }
  pScan->start(1, false);
  pScan->clearResults();
  int n = 0;
  for (int i = 0; i < 4; i++) {
    seen[i] = rssiCnt[i] >= 3;
    avg[i] = seen[i] ? (float)rssiSum[i] / rssiCnt[i] : -100.0f;
    if (seen[i]) n++;
  }
  return n;
}

// Weighted average of the K closest fingerprints (closeness measured in dB).
bool fingerprintFix(const float avg[4], const bool seen[4], float &x, float &y) {
  if (fpCount < 3) return false;
  const int K = 4;
  float bd[K]; int bi[K];
  for (int k = 0; k < K; k++) { bd[k] = 1e9f; bi[k] = -1; }
  int ns = 0; for (int i = 0; i < 4; i++) if (seen[i]) ns++;
  if (ns < 2) return false;
  for (int j = 0; j < fpCount; j++) {
    float sum = 0;
    for (int i = 0; i < 4; i++) if (seen[i]) { float df = avg[i] - fpTable[j].r[i]; sum += df * df; }
    float dist = sqrtf(sum / ns);                      // RMS difference in dB
    for (int k = 0; k < K; k++) {                      // insert into sorted top-K
      if (dist < bd[k]) {
        for (int m = K - 1; m > k; m--) { bd[m] = bd[m - 1]; bi[m] = bi[m - 1]; }
        bd[k] = dist; bi[k] = j; break;
      }
    }
  }
  float wsum = 0, sx = 0, sy = 0;
  for (int k = 0; k < K; k++) {
    if (bi[k] < 0) continue;
    float w = 1.0f / ((bd[k] + 0.5f) * (bd[k] + 0.5f));
    wsum += w; sx += w * fpTable[bi[k]].x; sy += w * fpTable[bi[k]].y;
  }
  if (wsum <= 0) return false;
  x = sx / wsum; y = sy / wsum;
  return true;
}

// "fp X Y": rover standing at X,Y -> 4 scans -> add a row and print it for pasting into fpTable.
void addFingerprint(float x, float y) {
  if (fpCount >= MAX_FP) { Serial.println("Fingerprint table full."); return; }
  float sum[4] = {0, 0, 0, 0}; int got[4] = {0, 0, 0, 0};
  Serial.println("Collecting 4 scans, keep the rover still...");
  for (int k = 0; k < 4; k++) {
    float avg[4]; bool seen[4];
    scanOnce(avg, seen);
    for (int i = 0; i < 4; i++) if (seen[i]) { sum[i] += avg[i]; got[i]++; }
  }
  for (int i = 0; i < 4; i++) if (got[i] < 2) { Serial.printf("Beacon %c not heard enough. Try again.\n", 'A' + i); return; }
  FpRow &f = fpTable[fpCount];
  f.x = x; f.y = y;
  for (int i = 0; i < 4; i++) f.r[i] = sum[i] / got[i];
  fpCount++;
  Serial.printf("Added (%d rows now). Paste this line into fpTable:\n  { %3.0f, %3.0f, { %.1ff, %.1ff, %.1ff, %.1ff } },\n",
                fpCount, x, y, f.r[0], f.r[1], f.r[2], f.r[3]);
}

bool localize(bool verbose) {
  float avg[4], d[4] = {0, 0, 0, 0}; bool seen[4];
  int n = scanOnce(avg, seen);
  for (int i = 0; i < 4; i++) {
    if (!seen[i]) { if (verbose) Serial.printf("  %c: not heard\n", 'A' + i); continue; }
    d[i] = clampf(REF_CM * powf(10.0f, (RSSI_REF[i] - avg[i]) / (10.0f * PATH_N)), 10.0f, 250.0f);
    if (verbose) Serial.printf("  %c: %.1f dBm (n=%d) -> %.0f cm (path-loss)\n", 'A' + i, avg[i], (int)rssiCnt[i], d[i]);
  }
  beaconsSeen = n;
  if (n < 3) return false;
  float fx = 0, fy = 0; bool ok = false; const char* how = "trilat";
#if USE_FINGERPRINT
  ok = fingerprintFix(avg, seen, fx, fy);
  if (ok) how = "fingerprint";
#endif
  if (!ok) { ok = trilaterate(d, seen, fx, fy); how = "trilat"; }
  if (!ok) return false;
  fx = clampf(fx, 0, SIDE_CM); fy = clampf(fy, 0, SIDE_CM);
  if (havePos) { px = FUSE_ALPHA * fx + (1 - FUSE_ALPHA) * px; py = FUSE_ALPHA * fy + (1 - FUSE_ALPHA) * py; }
  else { px = fx; py = fy; havePos = true; }
  if (verbose) Serial.printf("  BLE fix %.0f, %.0f (%s) | position %.0f, %.0f | heading %.0f\n", fx, fy, how, px, py, headingDeg);
  return true;
}

// ============ MOVEMENT ============
void turnTo(float target) {
  uint32_t t0 = millis();
  while (millis() - t0 < 4000) {
    updateHeading();
    float e = wrap180(target - headingDeg);
    if (fabsf(e) < TURN_TOL_DEG) break;
    int p = constrain((int)(MIN_PWM + fabsf(e) * 0.8f), MIN_PWM, TURN_PWM);
    int s = e > 0 ? 1 : -1;            // e > 0 = need to turn counter-clockwise
    rampMotors(-s * p, s * p);
    delay(5);
  }
  stopNow();
  for (int i = 0; i < 12; i++) { updateHeading(); delay(10); }   // let it settle
}

// returns 0 = done, 1 = obstacle, 2 = cancelled by "stop"
void handleSerial();
int driveStep(float cm, float hold, bool slow) {
  int pwm = slow ? SLOW_PWM : DRIVE_PWM;
  float spd = slow ? SPEED_SLOW_CMPS : SPEED_DRIVE_CMPS;
  uint32_t ms = (uint32_t)(cm / spd * 1000.0f), t0 = millis();
  int result = 0;
  while (millis() - t0 < ms) {
    updateHeading();
    int corr = constrain((int)(HOLD_KP * wrap180(hold - headingDeg)), -60, 60);
    rampMotors(pwm - corr, pwm + corr);
    if (tofMinMM() < OBSTACLE_MM) { result = 1; break; }
    if (Serial.available()) { handleSerial(); if (!running) { result = 2; break; } }
    delay(10);
  }
  uint32_t ran = millis() - t0;
  stopNow();
  float moved = spd * ran / 1000.0f;                       // odometry prediction
  px = clampf(px + moved * cosf(headingDeg * DEG2RAD), 0, SIDE_CM);
  py = clampf(py + moved * sinf(headingDeg * DEG2RAD), 0, SIDE_CM);
  delay(250);
  return result;
}

// ============ ROUTES ============
Wp corner(char c) {
  int i = c - 'A';
  return { BX[i] > 0 ? SIDE_CM - WP_INSET_CM : WP_INSET_CM, BY[i] > 0 ? SIDE_CM - WP_INSET_CM : WP_INSET_CM };
}
void beginRoute() {
  routeIdx = 0; stepsAtWp = 0; missed = 0; havePos = false; running = routeLen > 0;
  Serial.printf("Route started: %d waypoint(s).\n", routeLen);
}
void setRoute(const char* seq) {
  routeLen = 0;
  for (const char* p = seq; *p && routeLen < 8; p++) wps[routeLen++] = corner(*p);
  beginRoute();
}
void arrived() {
  stopNow(); running = false;
  Serial.println("ARRIVED. Route complete.");
  for (int i = 0; i < 3; i++) { sendMsg("ARR"); delay(100); }
}

// Gyro-only square: A->B->C->D->A. Start near A, facing B (+x), after "zero".
void runSquare() {
  running = true;
  for (int leg = 0; leg < 4 && running; leg++) {
    float target = wrap180(leg * 90.0f);          // 0 = toward B, 90 = toward C, 180 = toward D, -90 = back to A
    Serial.printf("Leg %d: heading %.0f\n", leg + 1, target);
    turnTo(target);
    float left = SQUARE_LEG_CM;
    while (left > 0 && running) {
      float c = left > STEP_CM ? STEP_CM : left;
      int r = driveStep(c, target, false);
      if (r != 0) { running = false; Serial.println("Stopped (obstacle or stop)."); break; }
      left -= c;
    }
    stopNow();
    Serial.printf("  heading now %.0f\n", headingDeg);
  }
  running = false;
  stopNow();
  Serial.println("Square done.");
}

// Square A->B->C->D->A using the gyro for heading AND the four beacons for position.
// Each leg: drive along the axis toward the next corner, stop, take a BLE fix,
// fuse it into the position, and use it to size the next leg.
void runSquareBLE() {
  running = true;
  const char order[5] = { 'A', 'B', 'C', 'D', 'A' };
  Wp a = corner('A');
  px = a.x; py = a.y; havePos = true;          // rover is placed at A, facing B
  Serial.printf("Start at A (%.0f,%.0f). Heading 0.\n", px, py);
  for (int leg = 0; leg < 4 && running; leg++) {
    float h = wrap180(leg * 90.0f);
    // corners of a square of side SQUARE_LEG_CM, with A at the start position
    int ci = order[leg + 1] - 'A';
    Wp w = { a.x + ((ci == 1 || ci == 2) ? SQUARE_LEG_CM : 0.0f), a.y + ((ci == 2 || ci == 3) ? SQUARE_LEG_CM : 0.0f) };
    turnTo(h);
    float dist = (w.x - px) * cosf(h * DEG2RAD) + (w.y - py) * sinf(h * DEG2RAD);
    dist = clampf(dist, 0.5f * SQUARE_LEG_CM, 1.3f * SQUARE_LEG_CM);
    Serial.printf("Leg %d to %c: heading %.0f, drive %.0f cm\n", leg + 1, order[leg + 1], h, dist);
    float left = dist;
    while (left > 0 && running) {
      float c = left > STEP_CM ? STEP_CM : left;
      int r = driveStep(c, h, false);
      if (r != 0) { running = false; Serial.println("Stopped (obstacle or stop)."); break; }
      left -= c;
    }
    stopNow();
    if (!running) break;
    delay(800);
    if (!localize(true)) Serial.println("  No BLE fix, using odometry.");
    float ex = w.x - px, ey = w.y - py;
    Serial.printf("  at corner %c: position %.0f,%.0f  (off by %.0f cm)\n", order[leg + 1], px, py, sqrtf(ex * ex + ey * ey));
  }
  running = false;
  stopNow();
  Serial.println("Square with beacons done.");
}

void handleSerial() {
  if (!Serial.available()) return;
  String s = Serial.readStringUntil('\n'); s.trim(); s.toLowerCase();
  if (s == "") return;
  if (s == "stop")          { stopNow(); running = false; Serial.println("Stopped."); }
  else if (s == "turn")     { headingDeg = 0; Serial.println("Turning left 90..."); turnTo(90); Serial.printf("Gyro says heading %.0f. Measure the real angle.\n", headingDeg); }
  else if (s == "sq")       runSquare();
  else if (s == "sqb")      runSquareBLE();
  else if (s == "abcd")     setRoute("ABCD");
  else if (s == "cw")       setRoute("ADCBA");
  else if (s == "ccw")      setRoute("ABCDA");
  else if (s == "diag ac")  setRoute("AC");
  else if (s == "diag bd")  setRoute("BD");
  else if (s.startsWith("go ") && s.length() == 4) {
    char c = toupper(s[3]);
    if (c >= 'A' && c <= 'D') { char q[2] = {c, 0}; setRoute(q); }
  }
  else if (s.startsWith("xy ")) {
    float x, y;
    if (sscanf(s.c_str() + 3, "%f %f", &x, &y) == 2) {
      wps[0] = { clampf(x, WP_INSET_CM, SIDE_CM - WP_INSET_CM), clampf(y, WP_INSET_CM, SIDE_CM - WP_INSET_CM) };
      routeLen = 1; beginRoute();
    }
  }
  else if (s == "scan")     { stopNow(); running = false; Serial.println("Scan:"); if (!localize(true)) Serial.println("  Not enough beacons for a fix."); }
  else if (s.startsWith("fp ")) {
    float x, y;
    if (sscanf(s.c_str() + 3, "%f %f", &x, &y) == 2) { stopNow(); running = false; addFingerprint(x, y); }
    else Serial.println("Usage: fp X Y   (rover standing at X,Y cm)");
  }
  else if (s == "fplist") {
    for (int j = 0; j < fpCount; j++) Serial.printf("  { %3.0f, %3.0f, { %.1ff, %.1ff, %.1ff, %.1ff } },\n", fpTable[j].x, fpTable[j].y, fpTable[j].r[0], fpTable[j].r[1], fpTable[j].r[2], fpTable[j].r[3]);
  }
  else if (s == "zero")     { headingDeg = 0; Serial.println("Heading set to 0 (facing +x)."); }
  else if (s == "test" || s == "test slow") {
    bool slow = (s == "test slow");
    int pwm = slow ? SLOW_PWM : DRIVE_PWM;
    Serial.println("Driving in 3 s. Put the rover on the floor, mark the front wheels.");
    delay(3000);
    uint32_t t0 = millis();
    while (millis() - t0 < 2000) { rampMotors(pwm, pwm); delay(10); }
    stopNow();
    Serial.printf("Done. Measure the distance: speed = cm / 2 -> %s\n", slow ? "SPEED_SLOW_CMPS" : "SPEED_DRIVE_CMPS");
  }
  else Serial.println("Commands: turn | sq | sqb | abcd | cw | ccw | diag ac | diag bd | go a-d | xy X Y | stop | scan | fp X Y | fplist | zero | test | test slow");
}

// ============ SETUP / LOOP ============
void setup() {
  Serial.begin(115200);
  delay(300);

  const int* all[] = { L_EN, L_IN1, L_IN2, R_EN, R_IN1, R_IN2 };
  for (int g = 0; g < 6; g++) for (int k = 0; k < 2; k++) pinMode(all[g][k], OUTPUT);
  stopNow();

  Wire.begin(SDA_PIN, SCL_PIN);
  imuOK = imuInit();
  if (!imuOK) {
    while (true) { Serial.println("MPU6050 not found. Check 3.3V, GND, SDA=21, SCL=22."); delay(2000); }
  }
  Serial.println("Calibrating gyro, keep the rover still...");
  calibrateGyro();
  lastImuUs = micros();
  headingDeg = 0;

#if USE_TOF
  tof1OK = tof1.begin();
  Serial.println(tof1OK ? "ToF 1 OK." : "ToF 1 not found (continuing without it).");
#endif
#if USE_TOF2
  Wire1.begin(SDA2_PIN, SCL2_PIN);
  tof2OK = tof2.begin(VL53L0X_I2C_ADDR, false, &Wire1);
  Serial.println(tof2OK ? "ToF 2 OK." : "ToF 2 not found (continuing without it).");
#endif

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
#if USE_ESPNOW
  esp_wifi_set_channel(ESPNOW_CH, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() == ESP_OK) {
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, BCAST, 6);
    peer.channel = ESPNOW_CH;
    peer.encrypt = false;
    esp_now_add_peer(&peer);
  } else Serial.println("ESP-NOW init failed (continuing without it).");
#endif

  BLEDevice::init("");
  pScan = BLEDevice::getScan();
  pScan->setAdvertisedDeviceCallbacks(new BeaconCB(), true);
  pScan->setActiveScan(false);
  pScan->setInterval(100);
  pScan->setWindow(99);

  Serial.println("Rover ready. Type a command (try: scan).");
#if AUTO_DEMO
  delay(5000);
  setRoute("ABCDA");
#endif
}

void loop() {
  handleSerial();
  updateHeading();
  if (!running) { delay(20); return; }

  if (!localize(false)) {
    if (++missed >= 3) { stopNow(); running = false; Serial.println("LOST: fewer than 3 beacons heard. Stopped."); }
    return;
  }
  missed = 0;
  sendMsg("POS");

  Wp t = wps[routeIdx];
  float dx = t.x - px, dy = t.y - py, dist = sqrtf(dx * dx + dy * dy);
  Serial.printf("pos %.0f,%.0f  hdg %.0f  -> wp%d (%.0f,%.0f)  %.0f cm  [%d beacons]\n",
                px, py, headingDeg, routeIdx, t.x, t.y, dist, beaconsSeen);

  if (dist < ARRIVE_CM || ++stepsAtWp > MAX_STEPS_PER_WP) {
    if (dist >= ARRIVE_CM) Serial.println("Waypoint skipped (too many steps).");
    routeIdx++; stepsAtWp = 0;
    if (routeIdx >= routeLen) arrived();
    return;
  }

  float bearing = atan2f(dy, dx) * RAD2DEG;
  if (fabsf(wrap180(bearing - headingDeg)) > TURN_START_DEG) turnTo(bearing);

  int r = driveStep(fminf(STEP_CM, dist), bearing, dist < 40.0f);
  if (r == 1) {
    Serial.println("Obstacle ahead, waiting...");
    uint32_t t0 = millis();
    while (tofMinMM() < OBSTACLE_MM && millis() - t0 < 5000 && running) { handleSerial(); delay(50); }
    if (running && tofMinMM() < OBSTACLE_MM) { running = false; Serial.println("Still blocked. Route cancelled."); }
  }
}

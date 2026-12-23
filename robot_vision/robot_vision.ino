// robot_vision.ino  (version 8.2 - motors + distance sensor + MPU-6050 gyro + watchdog)
// The robot drives by commands from the Raspberry Pi (or the laptop) running vision_drive.py.
//
// JOBS ARE SPLIT:
//   * PI / LAPTOP (camera) decides: dog, traffic lights, road, speed.
//   * ARDUINO drives the motors and reads the two sensors:
//       - VL53L1X distance sensor = last-moment CRASH GUARD (brakes FORWARD driving only, < 5 cm, 3 readings)
//       - MPU-6050 gyro           = only MEASURES (heading, turning speed, tilt) and reports it.
//         The Pi uses it to: stop when the robot is lifted / tipped over, never turn more than
//         ~75 degrees while searching for a lost road, and keep straight when the road is not seen.
//
// Pi -> Arduino (one line each, ~20x per second):
//     M <left> <right>      wheel speeds -255..255 (+ = forward)
//     S                     stop
//     Z                     set the heading to 0
// Arduino -> Pi (each 10x per second):
//     D <mm> <guard>                distance in mm (-1 = no sensor), guard 1 = crash guard is braking
//     I <heading> <turn> <tilt>     heading in 0.1 deg (+ = left), turning speed in 0.1 deg/s (+ = left),
//                                   tilt in whole degrees (0 = flat like at start, 90 = on its side)
//
// SAFETY
//   * WATCHDOG: if the Arduino ever freezes (sensor / power glitch), it restarts by itself within 4 s
//     and says "RESTARTED BY WATCHDOG" (motors stop during the restart)
//   * no command for 0.4 s (cable pulled, program closed) -> STOP
//   * no wheel ever gets more than MAX_PWM
//   * a loose sensor wire can never freeze the Arduino (I2C timeout) - that sensor is switched off and
//     reconnected later (only while the robot stands); the motors and the camera keep working.
//
// WIRING
//   FRONT driver (170 rpm): ENA ~3, IN1 4, IN2 7, IN3 A2, IN4 2, ENB ~9
//   REAR driver  (150 rpm): ENA ~10, IN1 8, IN2 12, IN3 5, IN4 6, ENB ~11
//   Distance sensor VL53L1X: VIN 5V, GND, SDA A4, SCL A5        (library: "VL53L1X" by Pololu)
//   MPU-6050 (GY-521):       VCC 5V, GND, SDA A4, SCL A5        (no library needed)
//       Both sensors share SDA and SCL. On the Elegoo board SDA/SCL are ALSO the two holes after AREF.
//       Mount the MPU-6050 flat and firmly (any direction is fine - it finds "up" by itself).
//       Keep the robot STILL for 2 seconds after switching on (the gyro measures its zero point).
//
// Close the Arduino IDE Serial Monitor before starting vision_drive.py.
// Uno clone with broken auto-reset: press RESET when "Global variables use..." appears while uploading.

#define USE_DISTANCE 1          // 0 = no distance sensor, 1 = VL53L1X
#define USE_IMU      1          // 0 = no MPU-6050,         1 = MPU-6050
#define GUARD_ENABLED 1         // 1 = last-moment crash guard brakes forward driving (< 5 cm). 0 = sensor only measures

// ---- tuned settings (unchanged from v7.5) ----
bool REV_LEFT_FRONT  = false;
bool REV_LEFT_REAR   = false;
bool REV_RIGHT_FRONT = false;
bool REV_RIGHT_REAR  = true;
bool FLIP_FRONT      = true;    // camera on the end with the 150 rpm motors
float LEFT_FWD  = 0.80;         // forward balance (stops the left curve)
float RIGHT_FWD = 1.00;
float FRONT_TRIM = 0.88;        // 170 rpm front motors slowed to match the 150 rpm rear ones
const int MAX_PWM  = 180;       // speed limit for every wheel (255 = full)
const int KICK_PWM = 190;       // short push when a wheel starts from standstill
const unsigned long KICK_MS = 60;
const unsigned long TIMEOUT_MS = 400;   // no command for this long -> stop

// ---- crash guard ----
const int DIST_OFFSET_MM = 0;   // if a ruler says 100 mm and it shows 112, put -12 here
const int guardMM = 50;         // brake only when something is closer than this (5 cm)
const int GUARD_SPEED_EXTRA = 15;   // + up to 1.5 cm more at full speed
const int GUARD_RELEASE_EXTRA = 30; // let go when it is 3 cm further than the brake distance
const uint8_t GUARD_ON_COUNT  = 3;  // valid "too close" readings IN A ROW to brake
const uint8_t GUARD_OFF_COUNT = 2;  // valid "free" readings in a row to let go

// ---- gyro ----
const uint8_t IMU_ADDR = 0x68;  // GY-521 with AD0 not connected (or to GND). AD0 to 5V -> 0x69
const bool HEADING_FLIP = false;    // if the heading counts the WRONG way (left turn = minus), set true
// ---------------------------------------------------------------

#include <avr/wdt.h>
#if USE_DISTANCE || USE_IMU
#include <Wire.h>
#endif
#if USE_DISTANCE
#include <VL53L1X.h>
VL53L1X tof;
bool tofOk = false;
#endif
int  distMM = -1;               // last good distance (median), -1 = unknown / no sensor
bool guardOn = false;

const uint8_t F_ENA = 3,  F_IN1 = 4, F_IN2 = 7,  F_IN3 = A2, F_IN4 = 2,  F_ENB = 9;
const uint8_t B_ENA = 10, B_IN1 = 8, B_IN2 = 12, B_IN3 = 5,  B_IN4 = 6,  B_ENB = 11;

void motor(uint8_t en, uint8_t a, uint8_t b, int s, bool rev) {
  if (rev) s = -s;
  digitalWrite(a, s > 0 ? HIGH : LOW);
  digitalWrite(b, s < 0 ? HIGH : LOW);
  analogWrite(en, constrain(abs(s), 0, 255));
}

void drive(int left, int right) {
  if (left > 0 && right > 0) { left = (int)(left * LEFT_FWD); right = (int)(right * RIGHT_FWD); }
  if (FLIP_FRONT) { int l = -right; int r = -left; left = l; right = r; }
  motor(F_ENA, F_IN1, F_IN2, (int)(left  * FRONT_TRIM), REV_LEFT_FRONT);
  motor(B_ENA, B_IN1, B_IN2, left,                      REV_LEFT_REAR);
  motor(F_ENB, F_IN3, F_IN4, (int)(right * FRONT_TRIM), REV_RIGHT_FRONT);
  motor(B_ENB, B_IN3, B_IN4, right,                     REV_RIGHT_REAR);
}

int wantL = 0, wantR = 0;       // what the Pi asked for
int curL = 0, curR = 0;         // what the wheels actually get
unsigned long lastCmd = 0;

bool forwardCmd(int l, int r) { return (l + r) > 20; }      // clearly driving forward

void applySpeeds() {
  int l = wantL, r = wantR;
  if (guardOn && forwardCmd(l, r)) { l = 0; r = 0; }       // guard only blocks FORWARD; back / turn allowed
  bool startL = (curL == 0 || (curL > 0) != (l > 0)) && l != 0;
  bool startR = (curR == 0 || (curR > 0) != (r > 0)) && r != 0;
  if (startL || startR) {                                   // short push so all wheels start together
    drive(l > 0 ? KICK_PWM : (l < 0 ? -KICK_PWM : 0), r > 0 ? KICK_PWM : (r < 0 ? -KICK_PWM : 0));
    delay(KICK_MS);
  }
  drive(l, r);
  curL = l; curR = r;
}

void setSpeeds(int l, int r) {
  wantL = constrain(l, -MAX_PWM, MAX_PWM);
  wantR = constrain(r, -MAX_PWM, MAX_PWM);
  applySpeeds();
}

bool standing() { return wantL == 0 && wantR == 0; }

// ======================= distance sensor + crash guard =======================
#if USE_DISTANCE
bool startSensor() {
  if (!tof.init()) return false;
  tof.setDistanceMode(VL53L1X::Short);    // most accurate up to ~1.3 m, best indoors
  tof.setMeasurementTimingBudget(50000);  // 50 ms per reading: steadier numbers
  tof.startContinuous(55);
  return true;
}

void sensorUpdate() {
  static unsigned long lastData = 0, lastTry = 0, lastValidT = 0, lastPoll = 0;
  static int hist[5] = {-1, -1, -1, -1, -1};
  static uint8_t hi = 0, nearCnt = 0, farCnt = 0;
  static int lastValid = -1;

  static bool firstCall = true;
  if (firstCall) { firstCall = false; lastData = millis(); lastTry = millis(); }   // v8.2: no false "LOST" right after start
  if (!tofOk) {                                         // (re)connect: only while STANDING, max every 3 s
    if (standing() && millis() - lastTry > 3000) {
      lastTry = millis();
      if (startSensor()) { tofOk = true; lastData = millis(); Serial.println(F("DISTANCE SENSOR OK")); }
    }
    return;
  }
  if (millis() - lastData > 600) {                      // no data -> wire came loose
    tofOk = false; distMM = -1; lastValid = -1; nearCnt = farCnt = 0;
    if (guardOn) { guardOn = false; applySpeeds(); }    // fail-open: camera keeps driving
    Serial.println(F("DISTANCE SENSOR LOST - camera drives alone, retrying"));
    return;
  }
  if (millis() - lastPoll < 15) return;                 // don't keep the I2C bus busy
  lastPoll = millis();
  if (!tof.dataReady()) return;
  lastData = millis();
  int mm = (int)tof.read(false) + DIST_OFFSET_MM;
  uint8_t st = (uint8_t)tof.ranging_data.range_status;  // 0 = valid, 3 = valid but very close, 13 = too close

  int speedPwm = (abs(wantL) + abs(wantR)) / 2;
  int brakeAt   = guardMM + (long)GUARD_SPEED_EXTRA * speedPwm / MAX_PWM;
  int releaseAt = brakeAt + GUARD_RELEASE_EXTRA;
  bool valid = (st == 0 || st == 3) && mm > 0 && mm < 3000;
  bool touching = (st == 13) && lastValid > 0 && lastValid < releaseAt && millis() - lastValidT < 500;

  if (valid) {
    lastValid = mm; lastValidT = millis();
    hist[hi] = mm; hi = (hi + 1) % 5;
    int v[5], n = 0;                                   // median of the last 5 valid readings
    for (uint8_t k = 0; k < 5; k++) if (hist[k] >= 0) v[n++] = hist[k];
    for (uint8_t x = 1; x < n; x++) { int t = v[x]; int y = x; while (y > 0 && v[y - 1] > t) { v[y] = v[y - 1]; y--; } v[y] = t; }
    distMM = v[n / 2];
  }

  if ((valid && mm < brakeAt) || touching) { nearCnt++; farCnt = 0; }
  else if (valid && mm > releaseAt)       { farCnt++;  nearCnt = 0; }
  else if (!valid && !touching)           { /* unsure reading: ignore */ }
  else                                     { nearCnt = 0; farCnt = 0; }

  if (!GUARD_ENABLED) return;                           // measuring only
  if (!guardOn && nearCnt >= GUARD_ON_COUNT && forwardCmd(wantL, wantR)) {
    guardOn = true; applySpeeds();                      // BRAKE now
  } else if (guardOn && farCnt >= GUARD_OFF_COUNT) {
    guardOn = false; applySpeeds();                     // free again
  }
}
#endif

// ======================= MPU-6050 gyro (heading, turning speed, tilt) =======================
#if USE_IMU
bool imuOk = false;
float headingDeg = 0;           // + = turned left since start / last Z
float rateDps = 0;              // turning speed, + = turning left
int   tiltDeg = 0;              // angle between "up" now and "up" at start
float gyroBias[3] = {0, 0, 0};  // raw gyro zero point
float upRef[3] = {0, 0, 1};     // gravity direction at start (unit vector, sensor axes)
unsigned long imuLastUs = 0;

bool imuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool imuRead(int16_t *ax, int16_t *g) {               // ax[3] accel, g[3] gyro (raw)
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(IMU_ADDR, (uint8_t)14) != 14) return false;
  uint8_t b[14];
  for (uint8_t i = 0; i < 14; i++) b[i] = Wire.read();
  for (uint8_t i = 0; i < 3; i++) {
    ax[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
    g[i]  = (int16_t)((b[8 + 2 * i] << 8) | b[9 + 2 * i]);
  }
  return true;
}

bool startImu() {                                     // wake up + measure the zero point (robot must stand still)
  if (!imuWrite(0x6B, 0x01)) return false;            // wake up, clock = gyro X (more stable)
  delay(30);
  imuWrite(0x1A, 0x03);                               // low-pass filter ~44 Hz: ignores motor shaking
  imuWrite(0x1B, 0x08);                               // gyro +-500 deg/s  (65.5 per deg/s)
  imuWrite(0x1C, 0x00);                               // accel +-2 g       (16384 per g)
  delay(20);
  long gs[3] = {0, 0, 0}, as[3] = {0, 0, 0};
  int16_t a[3], g[3];
  uint8_t n = 0;
  for (uint8_t k = 0; k < 100; k++) {                 // ~0.5 s
    if (imuRead(a, g)) { for (uint8_t i = 0; i < 3; i++) { gs[i] += g[i]; as[i] += a[i]; } n++; }
    delay(5);
  }
  if (n < 50) return false;
  float len = 0;
  for (uint8_t i = 0; i < 3; i++) { gyroBias[i] = (float)gs[i] / n; upRef[i] = (float)as[i] / n; len += upRef[i] * upRef[i]; }
  len = sqrt(len);
  if (len < 8000) return false;                       // no gravity measured -> not a real reading
  for (uint8_t i = 0; i < 3; i++) upRef[i] /= len;
  headingDeg = 0; rateDps = 0; tiltDeg = 0;
  imuLastUs = micros();
  return true;
}

void imuUpdate() {
  static unsigned long lastPoll = 0, lastTry = 0, lastGood = 0;
  if (!imuOk) {
    if (standing() && millis() - lastTry > 3000) {     // reconnect only while standing still
      lastTry = millis();
      if (startImu()) { imuOk = true; lastGood = millis(); Serial.println(F("GYRO OK")); }
    }
    return;
  }
  if (millis() - lastPoll < 10) return;               // 100 readings per second
  lastPoll = millis();
  int16_t a[3], g[3];
  if (!imuRead(a, g)) {
    if (millis() - lastGood > 500) { imuOk = false; Serial.println(F("GYRO LOST - check MPU-6050 wires, retrying")); }
    return;
  }
  lastGood = millis();
  unsigned long nowUs = micros();
  float dt = (nowUs - imuLastUs) * 1e-6;
  imuLastUs = nowUs;
  if (dt > 0.1) dt = 0.1;
  // turning speed around "up" (works whichever way the board is mounted)
  float w = 0;
  for (uint8_t i = 0; i < 3; i++) w += ((float)g[i] - gyroBias[i]) * upRef[i];
  w /= 65.5;                                          // deg/s
  if (HEADING_FLIP) w = -w;
  // standing still: slowly re-learn the zero point, so the heading does not drift
  if (standing() && fabs(w) < 2.0) {
    for (uint8_t i = 0; i < 3; i++) gyroBias[i] += 0.002 * ((float)g[i] - gyroBias[i]);
  }
  if (fabs(w) < 0.3) w = 0;                           // ignore tiny noise
  rateDps = 0.7 * rateDps + 0.3 * w;
  headingDeg += w * dt;
  if (headingDeg > 1800) headingDeg -= 3600;          // keep the number small
  if (headingDeg < -1800) headingDeg += 3600;
  // tilt = angle between gravity now and gravity at start
  float len = sqrt((float)a[0] * a[0] + (float)a[1] * a[1] + (float)a[2] * a[2]);
  if (len > 4000) {
    float c = (a[0] * upRef[0] + a[1] * upRef[1] + a[2] * upRef[2]) / len;
    c = constrain(c, -1.0, 1.0);
    float t = acos(c) * 57.2958;
    tiltDeg = (int)(0.8 * tiltDeg + 0.2 * t + 0.5);
  }
}
#endif

// ======================= serial commands =======================
char line[32];
uint8_t len = 0;

void handleLine() {
  line[len] = 0;
  if (line[0] == 'M') {
    int l = 0, r = 0;
    if (sscanf(line + 1, "%d %d", &l, &r) == 2) { setSpeeds(l, r); lastCmd = millis(); }
  } else if (line[0] == 'S') {
    setSpeeds(0, 0); lastCmd = millis();
  } else if (line[0] == 'Z') {
#if USE_IMU
    headingDeg = 0;
#endif
  }
  len = 0;
}

void report() {
  static unsigned long last = 0;
  if (millis() - last < 100) return;
  last = millis();
  Serial.print(F("D ")); Serial.print(distMM); Serial.print(' '); Serial.println(guardOn ? 1 : 0);
#if USE_IMU
  if (imuOk) {
    Serial.print(F("I ")); Serial.print((long)(headingDeg * 10)); Serial.print(' ');
    Serial.print((long)(rateDps * 10)); Serial.print(' '); Serial.println(tiltDeg);
  }
#endif
}

// why did the Arduino (re)start? Optiboot (Uno bootloader) hands the reset flags over in register r2
uint8_t resetCause __attribute__((section(".noinit")));
void getResetCause(void) __attribute__((naked)) __attribute__((used)) __attribute__((section(".init0")));
void getResetCause(void) { __asm__ __volatile__ ("sts %0, r2\n" : "=m" (resetCause) :); }

void setup() {
  const uint8_t pins[] = {F_ENA, F_IN1, F_IN2, F_IN3, F_IN4, F_ENB,
                          B_ENA, B_IN1, B_IN2, B_IN3, B_IN4, B_ENB};
  for (uint8_t p : pins) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  drive(0, 0);
  Serial.begin(115200);
  resetCause |= MCUSR; MCUSR = 0; wdt_disable();
  Serial.println(F("STARTING robot_vision v8.2 (distance + gyro + watchdog)"));
  if (resetCause & _BV(WDRF))  Serial.println(F("RESTARTED BY WATCHDOG - the Arduino had frozen (sensor wire / power?)"));
  if (resetCause & _BV(BORF))  Serial.println(F("RESTARTED: POWER DIP (brown-out) - 5V too low"));
#if USE_DISTANCE || USE_IMU
  Serial.println(F("checking sensors... (if it stops here: sensor wires, or set USE_DISTANCE / USE_IMU to 0)"));
  Serial.flush();
  Wire.begin();
  Wire.setClock(100000);                    // slow + safe: works with long wires
  Wire.setWireTimeout(3000, true);          // a loose wire can't freeze the Arduino
#endif
#if USE_DISTANCE
  tof.setTimeout(150);
  delay(50);
  for (uint8_t t = 0; t < 5 && !tofOk; t++) { tofOk = startSensor(); if (!tofOk) delay(100); }
  if (tofOk) Serial.println(F("DISTANCE SENSOR OK"));
  else {
    Wire.beginTransmission(0x29);
    if (Wire.endTransmission() == 0) Serial.println(F("Distance sensor answers at 0x29 but init failed - check 5V / GND"));
    else Serial.println(F("DISTANCE SENSOR NOT FOUND - check VIN 5V / GND / SDA / SCL (keeps retrying)"));
  }
#endif
#if USE_IMU
  Serial.println(F("gyro: keep the robot STILL..."));
  for (uint8_t t = 0; t < 3 && !imuOk; t++) { imuOk = startImu(); if (!imuOk) delay(100); }
  if (imuOk) Serial.println(F("GYRO OK"));
  else {
    Wire.beginTransmission(IMU_ADDR);
    if (Wire.endTransmission() == 0) Serial.println(F("Gyro answers but gives no data - check 5V / GND"));
    else Serial.println(F("GYRO (MPU-6050) NOT FOUND - check VCC 5V / GND / SDA / SCL (keeps retrying)"));
  }
#endif
  Serial.println(F("READY"));
  wdt_enable(WDTO_4S);                      // from now on: frozen for 4 s -> automatic restart
}

void loop() {
  wdt_reset();                              // "still alive" for the watchdog
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { if (len) handleLine(); }
    else if (len < sizeof(line) - 1) line[len++] = c;
  }
#if USE_DISTANCE
  sensorUpdate();
#endif
#if USE_IMU
  imuUpdate();
#endif
  report();
  if ((wantL || wantR) && millis() - lastCmd > TIMEOUT_MS) {   // Pi went quiet -> stop
    setSpeeds(0, 0);
  }
}

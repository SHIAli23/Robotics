// robot_vision.ino  (version 7 - sensor measures only, crash guard switchable) - the robot drives by commands from the laptop (vision_drive.py)
//
// RIGHT NOW (GUARD_ENABLED 0): the distance sensor only MEASURES and reports to the laptop.
// It cannot stop, slow or steer the robot. Set GUARD_ENABLED 1 later to let it brake at 5 cm.
//
// JOBS ARE SPLIT:
//   * LAPTOP (camera)  decides: dog, traffic lights, lanes, speed.
//   * ARDUINO (distance sensor) is ONLY a CRASH GUARD: it brakes when the robot is driving FORWARD
//     and is about to hit something. It never decides anything else and never fights the camera.
//
// Laptop -> Arduino (one line each, ~20x per second):
//     M <left> <right>      wheel speeds -255..255 (+ = forward)
//     S                     stop
// Arduino -> laptop (10x per second):
//     D <mm> <guard>        distance in mm (-1 = no sensor) and 1 if the crash guard is braking
//
// SAFETY
//   * no command for 0.4 s (cable pulled, program closed) -> STOP
//   * no wheel ever gets more than MAX_PWM
//   * crash guard: brakes only when
//       - the robot is going FORWARD, and
//       - 3 readings in a row are VALID and closer than 5 cm (6.5 cm at full speed)
//     It lets go when 2 readings in a row are clearly further away (no on/off flicker).
//     The sensor is read gently (at most every 15 ms) and is only reconnected while the robot STANDS,
//     so it can never slow down the motors or the USB commands.
//     Bad / unsure readings are IGNORED (they can't stop the robot). If the sensor is lost
//     (loose wire) the guard switches itself off and the camera keeps driving; it reconnects by itself.
//
// WIRING (unchanged):
//   FRONT driver (170 rpm): ENA ~3, IN1 4, IN2 7, IN3 A2, IN4 2, ENB ~9
//   REAR driver  (150 rpm): ENA ~10, IN1 8, IN2 12, IN3 5, IN4 6, ENB ~11
//   Distance sensor VL53L1X: VIN 5V, GND GND, SDA A4, SCL A5   (library: "VL53L1X" by Pololu)
//
// Close the Arduino IDE (and its Serial Monitor) before starting vision_drive.py.

#define USE_DISTANCE 1          // 0 = no distance sensor, 1 = VL53L1X on A4/A5
#define GUARD_ENABLED 0         // 0 = sensor ONLY MEASURES (zero influence on driving)  1 = crash guard may brake

// ---- tuned settings (from robot_monday34) ----
bool REV_LEFT_FRONT  = false;
bool REV_LEFT_REAR   = false;
bool REV_RIGHT_FRONT = false;
bool REV_RIGHT_REAR  = true;
bool FLIP_FRONT      = true;    // true = the 150 rpm end is the FRONT (camera goes on this end!)
float LEFT_FWD  = 0.80;         // forward balance (stops the left curve)
float RIGHT_FWD = 1.00;
float FRONT_TRIM = 0.88;        // 170 rpm front motors slowed to match the 150 rpm rear ones
const int MAX_PWM  = 180;       // speed limit for every wheel (255 = full)
const int KICK_PWM = 190;       // short push when a wheel starts from standstill
const unsigned long KICK_MS = 60;
const unsigned long TIMEOUT_MS = 400;   // no command for this long -> stop

// ---- crash guard ----
const int DIST_OFFSET_MM = 0;   // accuracy fix: if a ruler says 100 mm and it shows 112, put -12 here
const int guardMM = 50;         // brake only when something is closer than this (5 cm) - LAST-MOMENT safety only
const int GUARD_SPEED_EXTRA = 15;   // + up to 1.5 cm more at full speed (needs longer to stop)
const int GUARD_RELEASE_EXTRA = 30; // let go when it is 3 cm further than the brake distance
const uint8_t GUARD_ON_COUNT  = 3;  // valid "too close" readings IN A ROW to brake (no false stops)
const uint8_t GUARD_OFF_COUNT = 2;  // valid "free" readings in a row to let go
// ---------------------------------------------------------------

#if USE_DISTANCE
#include <Wire.h>
#include <VL53L1X.h>
VL53L1X tof;
bool tofOk = false;
#endif
int  distMM = -1;               // last good distance (median of 3), -1 = unknown / no sensor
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

int wantL = 0, wantR = 0;       // what the laptop asked for
int curL = 0, curR = 0;         // what the wheels actually get
unsigned long lastCmd = 0;

bool forwardCmd(int l, int r) { return (l + r) > 20; }      // clearly driving forward

void applySpeeds() {
  int l = wantL, r = wantR;
  if (guardOn && forwardCmd(l, r)) { l = 0; r = 0; }       // guard only blocks FORWARD; back / turn allowed
  // starting from standstill (or reversing): short push so all wheels start together
  bool startL = (curL == 0 || (curL > 0) != (l > 0)) && l != 0;
  bool startR = (curR == 0 || (curR > 0) != (r > 0)) && r != 0;
  if (startL || startR) {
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

  if (!tofOk) {                                         // (re)connect: only while STANDING, max every 3 s
    if (wantL == 0 && wantR == 0 && millis() - lastTry > 3000) {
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

  // ---- classify this ONE reading ----
  int speedPwm = (abs(wantL) + abs(wantR)) / 2;
  int brakeAt   = guardMM + (long)GUARD_SPEED_EXTRA * speedPwm / MAX_PWM;
  int releaseAt = brakeAt + GUARD_RELEASE_EXTRA;
  bool valid = (st == 0 || st == 3) && mm > 0 && mm < 3000;
  bool touching = (st == 13) && lastValid > 0 && lastValid < releaseAt && millis() - lastValidT < 500;
  // "touching" = it was already close a moment ago and now got too close to measure -> still close

  if (valid) {
    lastValid = mm; lastValidT = millis();
    hist[hi] = mm; hi = (hi + 1) % 5;
    int v[5], n = 0;                                   // median of the last 5 valid readings = steady, accurate
    for (uint8_t k = 0; k < 5; k++) if (hist[k] >= 0) v[n++] = hist[k];
    for (uint8_t x = 1; x < n; x++) { int t = v[x]; int y = x; while (y > 0 && v[y - 1] > t) { v[y] = v[y - 1]; y--; } v[y] = t; }
    distMM = v[n / 2];
  }

  if ((valid && mm < brakeAt) || touching) { nearCnt++; farCnt = 0; }
  else if (valid && mm > releaseAt)       { farCnt++;  nearCnt = 0; }
  else if (!valid && !touching)                { /* unsure reading: ignore, change nothing */ }
  else                                          { nearCnt = 0; farCnt = 0; }   // between: hold state

  // ---- decide ----
  if (!GUARD_ENABLED) return;                           // measuring only - never touches the motors
  if (!guardOn && nearCnt >= GUARD_ON_COUNT && forwardCmd(wantL, wantR)) {
    guardOn = true; applySpeeds();                      // BRAKE now
  } else if (guardOn && farCnt >= GUARD_OFF_COUNT) {
    guardOn = false; applySpeeds();                     // free again -> laptop's command continues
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
  }
  len = 0;
}

void report() {
  static unsigned long last = 0;
  if (millis() - last < 100) return;
  last = millis();
  Serial.print(F("D ")); Serial.print(distMM); Serial.print(' '); Serial.println(guardOn ? 1 : 0);
}

void setup() {
  const uint8_t pins[] = {F_ENA, F_IN1, F_IN2, F_IN3, F_IN4, F_ENB,
                          B_ENA, B_IN1, B_IN2, B_IN3, B_IN4, B_ENB};
  for (uint8_t p : pins) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  drive(0, 0);
  Serial.begin(115200);
#if USE_DISTANCE
  Wire.begin();
  Wire.setClock(100000);                    // slow + safe: works with long / unsoldered wires
  Wire.setWireTimeout(3000, true);          // a loose wire can't freeze the Arduino
  tof.setTimeout(150);
  delay(50);
  for (uint8_t t = 0; t < 5 && !tofOk; t++) { tofOk = startSensor(); if (!tofOk) delay(100); }
  if (tofOk) Serial.println(F("DISTANCE SENSOR OK"));
  else {
    Wire.beginTransmission(0x29);
    if (Wire.endTransmission() == 0) Serial.println(F("Sensor answers at 0x29 but init failed - check 5V / GND"));
    else Serial.println(F("DISTANCE SENSOR NOT FOUND - check VIN 5V / GND / SDA A4 / SCL A5 (keeps retrying)"));
  }
#endif
  Serial.println(F("READY"));
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { if (len) handleLine(); }
    else if (len < sizeof(line) - 1) line[len++] = c;
  }
#if USE_DISTANCE
  sensorUpdate();
#endif
  report();
  if ((wantL || wantR) && millis() - lastCmd > TIMEOUT_MS) {   // laptop went quiet -> stop
    setSpeeds(0, 0);
  }
}

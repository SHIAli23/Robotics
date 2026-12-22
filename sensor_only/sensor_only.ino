// sensor_only.ino - the robot drives using ONLY the distance sensor. No camera, no laptop program.
//
// What it does (simple):
//   waits 3 s after start -> drives slowly straight forward
//   -> something in front: STOPS and WAITS -> the way is free again: drives on.
//   No sensor reading -> it stands still (never drives blind).
//
// Upload it with the Arduino IDE. To see the distance live: Tools -> Serial Monitor, 115200 baud,
// or close the IDE and double-click 8_SENSOR_VIEW.bat.
// STOP / GO: in 8_SENSOR_VIEW.bat press SPACE (stop / go) or ESC (stop),
//            or in the Serial Monitor type  s  (stop)  or  g  (go)  and press Enter.
// To go back to the camera robot: upload robot_vision.ino again.
//
// Needs the library "VL53L1X" by Pololu (Tools -> Manage Libraries).
// Wiring: motors as always, sensor VIN 5V, GND GND, SDA A4, SCL A5.

#include <Wire.h>
#include <VL53L1X.h>

// ---------------- settings you may change ----------------
const int SPEED      = 85;    // forward speed (0-255) - slow and easy to control. Wheels don't move? try 90-95
const int CAMERA_AHEAD_MM = 40; // MEASURE THIS: how many mm the camera (or anything) sticks out IN FRONT of the sensor
const int GAP_MM     = 50;    // free space left between the front of the robot and the object (5 cm)
const int STOP_MM    = GAP_MM + CAMERA_AHEAD_MM + 20;   // + ~2 cm the robot rolls before it stands
const int GO_MM      = STOP_MM + 40;  // drive on only when the way is free again by 4 cm more (no stop-go flicker)
const int BRAKE_PWM = 120, BRAKE_MS = 50;   // short reverse pulse = stops right away, no rolling
// ----------------------------------------------------------

// motor tuning (same as the main robot)
bool REV_LEFT_FRONT = false, REV_LEFT_REAR = false, REV_RIGHT_FRONT = false, REV_RIGHT_REAR = true;
bool FLIP_FRONT = true;
float LEFT_FWD = 0.80, RIGHT_FWD = 1.00, FRONT_TRIM = 0.88;

const uint8_t F_ENA = 3,  F_IN1 = 4, F_IN2 = 7,  F_IN3 = A2, F_IN4 = 2,  F_ENB = 9;
const uint8_t B_ENA = 10, B_IN1 = 8, B_IN2 = 12, B_IN3 = 5,  B_IN4 = 6,  B_ENB = 11;

VL53L1X sensor;
bool sensorOk = false;
int dist = -1;                      // distance in mm shown on screen (median of the last 5 good readings)
int rawMM = -1;                     // the newest good reading - used for stopping (no delay)
const int FREE_MM = 2000;           // "nothing in range" = free road
unsigned long lastGood = 0;

void motor(uint8_t en, uint8_t a, uint8_t b, int s, bool rev) {
  if (rev) s = -s;
  digitalWrite(a, s > 0 ? HIGH : LOW);
  digitalWrite(b, s < 0 ? HIGH : LOW);
  analogWrite(en, constrain(abs(s), 0, 255));
}

int curL = 0, curR = 0;
void drive(int left, int right) {
  // short push when a wheel starts from standstill, so all wheels start together
  if ((curL == 0 && left != 0) || (curR == 0 && right != 0)) {
    int kl = left > 0 ? 190 : (left < 0 ? -190 : 0), kr = right > 0 ? 190 : (right < 0 ? -190 : 0);
    curL = left; curR = right;
    drive(kl, kr);
    curL = left; curR = right;
    delay(60);
  }
  curL = left; curR = right;
  if (left > 0 && right > 0) { left = left * LEFT_FWD; right = right * RIGHT_FWD; }
  if (FLIP_FRONT) { int l = -right, r = -left; left = l; right = r; }
  motor(F_ENA, F_IN1, F_IN2, left * FRONT_TRIM,  REV_LEFT_FRONT);
  motor(B_ENA, B_IN1, B_IN2, left,               REV_LEFT_REAR);
  motor(F_ENB, F_IN3, F_IN4, right * FRONT_TRIM, REV_RIGHT_FRONT);
  motor(B_ENB, B_IN3, B_IN4, right,              REV_RIGHT_REAR);
}

bool startSensor() {
  if (!sensor.init()) return false;
  sensor.setDistanceMode(VL53L1X::Short);      // most accurate indoors (up to ~1.3 m)
  sensor.setMeasurementTimingBudget(33000);    // 33 ms per reading = reacts faster
  sensor.setROISize(8, 8);                     // narrow beam (~15 deg instead of 27): doesn't see the floor / own robot
  sensor.startContinuous(35);
  return true;
}

// reads the sensor; returns true when there is a new GOOD reading
bool readSensor() {
  static int hist[5] = {-1, -1, -1, -1, -1};
  static uint8_t i = 0;
  static unsigned long lastTry = 0, lastData = 0;
  static uint8_t noTarget = 0;
  if (!sensorOk) {
    if (curL == 0 && curR == 0 && millis() - lastTry > 2000) {
      lastTry = millis(); sensorOk = startSensor();
      if (sensorOk) { lastData = millis(); Serial.println(F("DISTANCE SENSOR OK")); }
    }
    return false;
  }
  if (lastData == 0) lastData = millis();
  if (!sensor.dataReady()) {
    if (millis() - lastData > 500) {                     // sensor stopped answering = wire loose
      sensorOk = false; dist = -1; rawMM = -1;
      Serial.println(F("DISTANCE SENSOR LOST - check the 4 wires (VIN 5V, GND, SDA A4, SCL A5)"));
    }
    return false;
  }
  lastData = millis();
  int mm = sensor.read(false);
  uint8_t st = sensor.ranging_data.range_status;
  bool valid = (st == 0 || st == 3) && mm > 0 && mm < 3000;
  if (!valid) {
    // The sensor answers but sees nothing clearly in front -> the way is FREE (drive normally).
    // Only a CLEAR, close reading (2 in a row) can stop the robot.
    rawMM = FREE_MM; lastGood = millis();
    if (++noTarget >= 3) { dist = FREE_MM; for (uint8_t k = 0; k < 5; k++) hist[k] = -1; }
    return true;
  }
  noTarget = 0;
  rawMM = mm;
  hist[i] = mm; i = (i + 1) % 5;
  int v[5], n = 0;
  for (uint8_t k = 0; k < 5; k++) if (hist[k] >= 0) v[n++] = hist[k];
  for (uint8_t a = 1; a < n; a++) { int t = v[a], b = a; while (b > 0 && v[b - 1] > t) { v[b] = v[b - 1]; b--; } v[b] = t; }
  dist = v[n / 2];
  lastGood = millis();
  return true;
}

void setup() {
  const uint8_t pins[] = {F_ENA, F_IN1, F_IN2, F_IN3, F_IN4, F_ENB, B_ENA, B_IN1, B_IN2, B_IN3, B_IN4, B_ENB};
  for (uint8_t p : pins) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(100000);
  Wire.setWireTimeout(3000, true);
  sensor.setTimeout(150);
  for (uint8_t t = 0; t < 5 && !sensorOk; t++) { sensorOk = startSensor(); if (!sensorOk) delay(100); }
  Serial.println(sensorOk ? F("DISTANCE SENSOR OK") : F("DISTANCE SENSOR NOT FOUND - check wires (keeps trying)"));
  Serial.println(F("Starting in 3 seconds ..."));
  delay(3000);
}

bool paused = false, blocked = false;
uint8_t nearCount = 0, clearCount = 0;

void printDist() {
  static unsigned long last = 0;
  if (millis() - last < 250) return;
  last = millis();
  Serial.print(F("distance: "));
  if (dist >= FREE_MM) Serial.println(F("free (nothing within 1.3 m)"));
  else if (dist > 0) { Serial.print(dist / 10.0, 1); Serial.println(F(" cm")); }
  else Serial.println(F("-- (no sensor reading)"));
}

void loop() {
  while (Serial.available()) {                                 // STOP / GO from the laptop
    char c = Serial.read();
    if (c == 's' || c == 'S' || c == ' ') {
      if (!paused) { paused = true; drive(0, 0); Serial.println(F("STOPPED by button - press SPACE / type g to go")); }
    } else if (c == 'g' || c == 'G') {
      if (paused) { paused = false; Serial.println(F("GO - driving")); }
    }
  }
  bool fresh = readSensor();
  printDist();
  if (paused) return;

  bool ok = sensorOk && dist > 0 && millis() - lastGood < 400;
  if (!ok) {                                                   // never drive blind
    if (curL != 0 || curR != 0) Serial.println(F("NO SENSOR READING - standing still"));
    drive(0, 0);
    return;
  }
  if (fresh) {
    if (rawMM < STOP_MM) { nearCount++; clearCount = 0; }
    else if (rawMM > GO_MM) { clearCount++; nearCount = 0; }
    else { nearCount = 0; clearCount = 0; }
  }
  if (!blocked && nearCount >= 2) {                            // 2 readings in a row = really something there
    blocked = true;
    drive(-BRAKE_PWM, -BRAKE_PWM); delay(BRAKE_MS); drive(0, 0);
    Serial.print(F("OBSTACLE at ")); Serial.print(rawMM / 10); Serial.println(F(" cm - STOP, waiting until it's gone"));
  } else if (blocked && clearCount >= 3) {                     // free for 3 readings -> go on
    blocked = false;
    Serial.println(F("free - driving"));
  }
  if (blocked) drive(0, 0);
  else drive(SPEED, SPEED);
}

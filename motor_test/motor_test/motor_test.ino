/*
  motor_test.ino - AEGIS-4 Vision, Assignment 2 motor test (Member 2)

  Hardware: Arduino Uno + 2x L298N drivers + 4 DC gear motors + 3S LiPo (11.1 V)

  Tests each motor forward / reverse / stop at three speeds, plus whole-robot
  commands (forward, backward, left, right, stop).

  SAFETY BUILT IN
   - Motors stop when the program starts.
   - Motors stop automatically after RUN_TIME_MS (no runaway).
   - Motors stop on any unrecognised command.
   - 's' or SPACE stops everything immediately.

  HOW TO USE
   1. Upload this sketch with the battery DISCONNECTED.
   2. Open Tools > Serial Monitor, set 9600 baud.
   3. Raise the robot so the wheels are off the table, then connect the battery.
   4. Type a command and press Enter:

      Pick a motor:   1 = front-left   2 = rear-left
                      3 = front-right  4 = rear-right   0 = all four
      Run it:         f = forward   r = reverse   s = stop
      Speed:          l = low   m = medium   h = high
      Whole robot:    w = forward   x = backward   a = turn left   d = turn right
      Other:          ? = show this help

      Example:  1  then  l  then  f   -> front-left motor, low speed, forward
*/

// ------------------------- SETTINGS -------------------------
// Max PWM (0-255). Battery 11.1 V minus ~2 V lost in the L298N = ~9-10 V
// at the motor at 255.  12 V motors -> 255 is fine.
// 6 V motors -> keep 150 or lower so they are not over-driven.
const int MAX_PWM = 150;

const int SPEED_PERCENT[3] = {50, 75, 100};   // low, medium, high (% of MAX_PWM)
const unsigned long RUN_TIME_MS = 2000;       // auto-stop after 2 s

// If a motor turns the wrong way on 'f', set its entry to true
// (or swap its two wires at the L298N terminal).
bool INVERT[4] = {false, false, false, false};

// ------------------------- PINS -----------------------------
// Driver A (left side)              Driver B (right side)
//   ENA -> 5  (front-left speed)      ENA -> 9  (front-right speed)
//   IN1 -> 2                          IN1 -> 12
//   IN2 -> 4                          IN2 -> 13
//   IN3 -> 7                          IN3 -> A0
//   IN4 -> 8                          IN4 -> A1
//   ENB -> 6  (rear-left speed)       ENB -> 10 (rear-right speed)
// Pins A4/A5 stay free for the VL53L1X distance sensor (I2C).
const char* NAMES[4] = {"FRONT-LEFT", "REAR-LEFT", "FRONT-RIGHT", "REAR-RIGHT"};
const int EN_PIN[4]  = {5, 6, 9, 10};
const int INA_PIN[4] = {2, 7, 12, A0};
const int INB_PIN[4] = {4, 8, 13, A1};

// ------------------------- STATE ----------------------------
int selected = 0;           // 0 = all, 1..4 = one motor
int speedLevel = 0;         // 0 low, 1 medium, 2 high
bool running = false;
unsigned long startedAt = 0;

int currentPwm() {
  return (long)MAX_PWM * SPEED_PERCENT[speedLevel] / 100;
}

// dir: +1 forward, -1 reverse, 0 stop
void setMotor(int m, int dir, int pwm) {
  if (INVERT[m]) dir = -dir;
  if (dir == 0) {
    analogWrite(EN_PIN[m], 0);
    digitalWrite(INA_PIN[m], LOW);
    digitalWrite(INB_PIN[m], LOW);
    return;
  }
  digitalWrite(INA_PIN[m], dir > 0 ? HIGH : LOW);
  digitalWrite(INB_PIN[m], dir > 0 ? LOW : HIGH);
  analogWrite(EN_PIN[m], pwm);
}

void stopAll() {
  for (int m = 0; m < 4; m++) setMotor(m, 0, 0);
  running = false;
}

// Run the selected motor (or all) in one direction
void runSelected(int dir) {
  stopAll();
  int pwm = currentPwm();
  for (int m = 0; m < 4; m++) {
    if (selected == 0 || selected == m + 1) setMotor(m, dir, pwm);
  }
  running = true;
  startedAt = millis();
  Serial.print(dir > 0 ? "FORWARD  " : "REVERSE  ");
  Serial.print(selected == 0 ? "ALL MOTORS" : NAMES[selected - 1]);
  Serial.print("  PWM ");
  Serial.print(pwm);
  Serial.print("  (auto-stop in ");
  Serial.print(RUN_TIME_MS / 1000.0, 1);
  Serial.println(" s)");
}

// Whole-robot movement: left = motors 0,1  right = motors 2,3
void drive(int leftDir, int rightDir, const char* label) {
  stopAll();
  int pwm = currentPwm();
  setMotor(0, leftDir, pwm);
  setMotor(1, leftDir, pwm);
  setMotor(2, rightDir, pwm);
  setMotor(3, rightDir, pwm);
  running = true;
  startedAt = millis();
  Serial.print("ROBOT ");
  Serial.print(label);
  Serial.print("  PWM ");
  Serial.println(pwm);
}

void printHelp() {
  Serial.println(F("\n=== AEGIS-4 MOTOR TEST ==="));
  Serial.println(F("Select: 1 FL | 2 RL | 3 FR | 4 RR | 0 ALL"));
  Serial.println(F("Run:    f forward | r reverse | s stop"));
  Serial.println(F("Speed:  l low | m medium | h high"));
  Serial.println(F("Robot:  w fwd | x back | a left | d right | SPACE stop"));
  Serial.print(F("Now: motor="));
  Serial.print(selected == 0 ? "ALL" : NAMES[selected - 1]);
  Serial.print(F("  speed="));
  Serial.print(speedLevel == 0 ? "LOW" : speedLevel == 1 ? "MEDIUM" : "HIGH");
  Serial.print(F(" (PWM "));
  Serial.print(currentPwm());
  Serial.println(F(")\n"));
}

void setup() {
  for (int m = 0; m < 4; m++) {
    pinMode(EN_PIN[m], OUTPUT);
    pinMode(INA_PIN[m], OUTPUT);
    pinMode(INB_PIN[m], OUTPUT);
  }
  stopAll();                       // SAFETY: stopped at start-up
  Serial.begin(9600);
  printHelp();
}

void loop() {
  // SAFETY: automatic stop after RUN_TIME_MS
  if (running && millis() - startedAt > RUN_TIME_MS) {
    stopAll();
    Serial.println("auto-stop");
  }

  if (!Serial.available()) return;
  char c = Serial.read();
  if (c == '\n' || c == '\r') return;          // ignore Enter key
  if (c >= 'A' && c <= 'Z') c = c - 'A' + 'a';  // accept capitals

  switch (c) {
    case '0': case '1': case '2': case '3': case '4':
      stopAll();
      selected = c - '0';
      Serial.print("Selected: ");
      Serial.println(selected == 0 ? "ALL MOTORS" : NAMES[selected - 1]);
      break;
    case 'l': speedLevel = 0; Serial.print("Speed LOW, PWM ");    Serial.println(currentPwm()); break;
    case 'm': speedLevel = 1; Serial.print("Speed MEDIUM, PWM "); Serial.println(currentPwm()); break;
    case 'h': speedLevel = 2; Serial.print("Speed HIGH, PWM ");   Serial.println(currentPwm()); break;
    case 'f': runSelected(+1); break;
    case 'r': runSelected(-1); break;
    case 'w': drive(+1, +1, "FORWARD");  break;
    case 'x': drive(-1, -1, "BACKWARD"); break;
    case 'a': drive(-1, +1, "TURN LEFT");  break;
    case 'd': drive(+1, -1, "TURN RIGHT"); break;
    case 's': case ' ':
      stopAll(); Serial.println("STOP"); break;
    case '?': printHelp(); break;
    default:
      stopAll();                     // SAFETY: unknown command -> stop
      Serial.print("Unknown command '");
      Serial.print(c);
      Serial.println("' -> motors stopped. Type ? for help.");
  }
}

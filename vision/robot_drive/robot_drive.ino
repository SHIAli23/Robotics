/*
  robot_drive.ino - AEGIS-4 Vision
  Receives wheel commands from robot_vision.py over USB and drives the
  4 motors through the two L298N boards. Same wiring as motor_test.ino.

  Message from the computer:   M,<left>,<right>\n    (-255 .. 255)
                               S\n                    (stop)

  SAFETY
   - Motors are stopped at power-up.
   - WATCHDOG: if no message arrives for 300 ms (program crashed, cable
     pulled, laptop asleep) the motors stop by themselves.
*/

const int MAX_PWM = 150;     // same meaning as in motor_test.ino (255 for 12 V motors)
const int MIN_PWM = 60;      // below this the motors just hum; raise if they don't start
const unsigned long WATCHDOG_MS = 300;

// FL, RL (left side, driver A)   FR, RR (right side, driver B)
const int EN_PIN[4]  = {5, 6, 9, 10};
const int INA_PIN[4] = {2, 7, 12, A0};
const int INB_PIN[4] = {4, 8, 13, A1};
bool INVERT[4] = {false, false, false, false};   // copy from motor_test if you changed it

char buf[32];
int len = 0;
unsigned long lastMsg = 0;

void setMotor(int m, int cmd) {          // cmd -255..255
  if (INVERT[m]) cmd = -cmd;
  if (cmd == 0) {
    analogWrite(EN_PIN[m], 0);
    digitalWrite(INA_PIN[m], LOW);
    digitalWrite(INB_PIN[m], LOW);
    return;
  }
  int mag = abs(cmd);
  int pwm = map(mag, 1, 255, MIN_PWM, MAX_PWM);
  digitalWrite(INA_PIN[m], cmd > 0 ? HIGH : LOW);
  digitalWrite(INB_PIN[m], cmd > 0 ? LOW : HIGH);
  analogWrite(EN_PIN[m], pwm);
}

void drive(int left, int right) {
  left = constrain(left, -255, 255);
  right = constrain(right, -255, 255);
  setMotor(0, left);  setMotor(1, left);
  setMotor(2, right); setMotor(3, right);
}

void handle(char* line) {
  if (line[0] == 'M' && line[1] == ',') {
    char* p = line + 2;
    int l = atoi(p);
    char* comma = strchr(p, ',');
    if (!comma) { drive(0, 0); return; }
    int r = atoi(comma + 1);
    drive(l, r);
    lastMsg = millis();
  } else {
    drive(0, 0);                          // 'S' or anything unknown -> stop
  }
}

void setup() {
  for (int m = 0; m < 4; m++) {
    pinMode(EN_PIN[m], OUTPUT);
    pinMode(INA_PIN[m], OUTPUT);
    pinMode(INB_PIN[m], OUTPUT);
  }
  drive(0, 0);
  Serial.begin(115200);
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      buf[len] = 0;
      handle(buf);
      len = 0;
    } else if (c != '\r' && len < (int)sizeof(buf) - 1) {
      buf[len++] = c;
    }
  }
  if (millis() - lastMsg > WATCHDOG_MS) drive(0, 0);
}

// Week2_TrackChallenge1_LineFollower.ino
// Group M10 (ID: 20806482) — EEEE1031 Project Week 2 (Tasks IV-V: Track Challenge 1)
// Dual custom LM358 Veroboard IR sensors: Left=A3, Right=A4 (both HIGH=White, LOW=Black)

#include <LiquidCrystal.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

const int SENSOR_LEFT  = A3;
const int SENSOR_RIGHT = A4;

const int ENA = 3,  IN1 = 12, IN2 = 13;
const int ENB = 11, IN3 = A1, IN4 = A2;

const bool INVERT_RIGHT_MOTOR = false;
const bool INVERT_LEFT_MOTOR  = true;

// Slow straight speed used in Week 2 to help sensors catch 45/90-degree corners
const int STRAIGHT_SPEED = 90;
const int TURN_SPEED     = 175;

const float V_MAX_CM_S = 40.0;
const int   DEADBAND   = 40;
const float TAU_MS     = 150.0;

int   cmdLeft = 0, cmdRight = 0;
float vLeft = 0, vRight = 0, distanceCm = 0;
unsigned long startMs = 0, lastOdoMs = 0, lastLCD = 0;

float targetSpeed(int cmd) {
  int mag = abs(cmd);
  if (mag <= DEADBAND) return 0;
  float v = V_MAX_CM_S * (mag - DEADBAND) / (255.0 - DEADBAND);
  return (cmd > 0) ? v : -v;
}

void updateOdometry() {
  unsigned long now = millis();
  if (now == lastOdoMs) return;
  float dt = (float)(now - lastOdoMs);
  float a = dt / TAU_MS;
  if (a > 1.0) a = 1.0;
  vLeft  += (targetSpeed(cmdLeft)  - vLeft)  * a;
  vRight += (targetSpeed(cmdRight) - vRight) * a;
  distanceCm += (vLeft + vRight) / 2.0 * dt / 1000.0;
  lastOdoMs = now;
}

void setRight(int speed) {
  cmdRight = speed;
  int pwm = abs(speed);
  if (pwm == 0) { digitalWrite(IN1, LOW); digitalWrite(IN2, LOW); analogWrite(ENA, 0); return; }
  bool fwd = (speed > 0);
  if (INVERT_RIGHT_MOTOR) fwd = !fwd;
  digitalWrite(IN1, fwd ? HIGH : LOW); digitalWrite(IN2, fwd ? LOW : HIGH);
  analogWrite(ENA, pwm);
}

void setLeft(int speed) {
  cmdLeft = speed;
  int pwm = abs(speed);
  if (pwm == 0) { digitalWrite(IN3, LOW); digitalWrite(IN4, LOW); analogWrite(ENB, 0); return; }
  bool fwd = (speed > 0);
  if (INVERT_LEFT_MOTOR) fwd = !fwd;
  digitalWrite(IN3, fwd ? HIGH : LOW); digitalWrite(IN4, fwd ? LOW : HIGH);
  analogWrite(ENB, pwm);
}

void Stop() {
  setRight(0);
  setLeft(0);
}

void setup() {
  pinMode(SENSOR_LEFT, INPUT);
  pinMode(SENSOR_RIGHT, INPUT);
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  Stop();

  lcd.begin(16, 2);
  lcd.print("Track Challenge1");
  delay(1200);
  lcd.clear();

  startMs = millis();
  lastOdoMs = startMs;
}

void loop() {
  updateOdometry();

  // Both Veroboards output HIGH over white board, LOW over black tape
  bool leftWhite  = (digitalRead(SENSOR_LEFT)  == HIGH);
  bool rightWhite = (digitalRead(SENSOR_RIGHT) == HIGH);

  if (leftWhite && rightWhite) {
    setLeft(STRAIGHT_SPEED);
    setRight(STRAIGHT_SPEED);
  } else if (!leftWhite && rightWhite) {
    setLeft(-TURN_SPEED);
    setRight(TURN_SPEED);
  } else if (leftWhite && !rightWhite) {
    setLeft(TURN_SPEED);
    setRight(-TURN_SPEED);
  } else {
    Stop();
  }

  if (millis() - lastLCD >= 200) {
    lastLCD = millis();
    lcd.setCursor(0, 0);
    lcd.print("T:");
    lcd.print((millis() - startMs) / 1000.0, 1);
    lcd.print("s      ");
    lcd.setCursor(0, 1);
    lcd.print("D:");
    lcd.print(distanceCm, 1);
    lcd.print("cm     ");
  }
  delay(2);
}

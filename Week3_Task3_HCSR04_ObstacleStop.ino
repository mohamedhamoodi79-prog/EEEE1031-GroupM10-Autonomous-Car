// Week3_Task3_HCSR04_ObstacleStop.ino
// Group M10 (ID: 20806482) — EEEE1031 Project Week 3 (Task III: Ultrasonic Obstacle Stop)
// HC-SR04 Wiring: VCC=5V, GND=GND, Trig=D2, Echo=A5

#include <LiquidCrystal.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

const int TRIG_PIN = 2;
const int ECHO_PIN = A5;

const int ENA = 3,  IN1 = 12, IN2 = 13;
const int ENB = 11, IN3 = A1, IN4 = A2;

const bool INVERT_RIGHT_MOTOR = false;
const bool INVERT_LEFT_MOTOR  = true;

const int DRIVE_LEFT_PWM  = 150;
const int DRIVE_RIGHT_PWM = 130;
const long STOP_DIST_CM   = 8;

unsigned long lastLCD = 0;

void setRight(int speed) {
  int pwm = abs(speed);
  if (pwm == 0) { digitalWrite(IN1, LOW); digitalWrite(IN2, LOW); analogWrite(ENA, 0); return; }
  bool fwd = (speed > 0);
  if (INVERT_RIGHT_MOTOR) fwd = !fwd;
  digitalWrite(IN1, fwd ? HIGH : LOW); digitalWrite(IN2, fwd ? LOW : HIGH);
  analogWrite(ENA, pwm);
}

void setLeft(int speed) {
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

long readDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10); // 10 us trigger burst
  digitalWrite(TRIG_PIN, LOW);
  long t = pulseIn(ECHO_PIN, HIGH, 30000);             // 30 ms timeout
  return (t == 0) ? 999 : (t * 0.0343) / 2.0;          // Distance in cm
}

void setup() {
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  Stop();

  lcd.begin(16, 2);
  lcd.print("HC-SR04 Obstacle");
  delay(1000);
  lcd.clear();
}

void loop() {
  long dist = readDistanceCm();
  bool obstacle = (dist <= STOP_DIST_CM);

  if (obstacle) {
    Stop();
  } else {
    setLeft(DRIVE_LEFT_PWM);
    setRight(DRIVE_RIGHT_PWM);
  }

  if (millis() - lastLCD >= 150) {
    lastLCD = millis();
    lcd.setCursor(0, 0);
    lcd.print("Dist: ");
    if (dist >= 999) lcd.print("--- cm   ");
    else { lcd.print(dist); lcd.print(" cm     "); }
    lcd.setCursor(0, 1);
    lcd.print(obstacle ? "Status: STOP    " : "Status: RUN     ");
  }
  delay(20);
}

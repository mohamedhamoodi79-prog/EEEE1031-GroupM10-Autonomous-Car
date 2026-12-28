// Week1_StraightDrive_LCD.ino
// Group M10 (ID: 20806482) — EEEE1031 Project Week 1 (Task V: 10 s Straight Drive + LCD)
// Pinout: LCD (D8, D9, D4-D7) | Right L298N (D3, D12, D13) | Left L298N (D11, A1, A2)

#include <LiquidCrystal.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// Right motors (Channel A) and Left motors (Channel B)
const int ENA = 3,  IN1 = 12, IN2 = 13;
const int ENB = 11, IN3 = A1, IN4 = A2;

const bool INVERT_RIGHT_MOTOR = false;
const bool INVERT_LEFT_MOTOR  = true;

// Demo PWM values compensating for leftward open-loop drift (Trial 4)
const int LEFT_PWM  = 155;
const int RIGHT_PWM = 130;

const unsigned long RUN_DURATION_MS = 10000;
unsigned long startMs = 0;
unsigned long lastLCD = 0;
bool finished = false;

void setRight(int speed) {
  int pwm = abs(speed);
  if (pwm == 0) {
    digitalWrite(IN1, LOW); digitalWrite(IN2, LOW); analogWrite(ENA, 0);
    return;
  }
  bool fwd = (speed > 0);
  if (INVERT_RIGHT_MOTOR) fwd = !fwd;
  digitalWrite(IN1, fwd ? HIGH : LOW);
  digitalWrite(IN2, fwd ? LOW : HIGH);
  analogWrite(ENA, pwm);
}

void setLeft(int speed) {
  int pwm = abs(speed);
  if (pwm == 0) {
    digitalWrite(IN3, LOW); digitalWrite(IN4, LOW); analogWrite(ENB, 0);
    return;
  }
  bool fwd = (speed > 0);
  if (INVERT_LEFT_MOTOR) fwd = !fwd;
  digitalWrite(IN3, fwd ? HIGH : LOW);
  digitalWrite(IN4, fwd ? LOW : HIGH);
  analogWrite(ENB, pwm);
}

void Stop() {
  setRight(0);
  setLeft(0);
}

void setup() {
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  Stop();

  lcd.begin(16, 2);
  lcd.print("Week 1: 10s Run");
  lcd.setCursor(0, 1);
  lcd.print("Starting...");
  delay(1500);

  lcd.clear();
  startMs = millis();
  setLeft(LEFT_PWM);
  setRight(RIGHT_PWM);
}

void loop() {
  if (finished) return;

  unsigned long elapsed = millis() - startMs;
  if (elapsed >= RUN_DURATION_MS) {
    Stop();
    finished = true;
    lcd.setCursor(0, 0); lcd.print("Time: 10.0 s    ");
    lcd.setCursor(0, 1); lcd.print("Status: DONE    ");
    return;
  }

  if (millis() - lastLCD >= 100) {
    lastLCD = millis();
    lcd.setCursor(0, 0);
    lcd.print("Time: ");
    lcd.print(elapsed / 1000.0, 1);
    lcd.print(" s   ");
    lcd.setCursor(0, 1);
    lcd.print("Status: RUN     ");
  }
}

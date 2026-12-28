// Week3_Task4_HC05_BluetoothRC.ino
// Group M10 (ID: 20806482) — EEEE1031 Project Week 3 (Task IV: HC-05 Bluetooth Control)
// HC-05 Wiring: TXD -> A3 (SoftwareSerial RX) | RXD <- A5 (SoftwareSerial TX via 1k/2k divider)

#include <SoftwareSerial.h>
#include <LiquidCrystal.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);
SoftwareSerial btSerial(A3, A5); // RX = A3, TX = A5

const int ENA = 3,  IN1 = 12, IN2 = 13;
const int ENB = 11, IN3 = A1, IN4 = A2;

const bool INVERT_RIGHT_MOTOR = false;
const bool INVERT_LEFT_MOTOR  = true;

const int DRIVE_PWM = 175;
const int TURN_PWM  = 185;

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

void showStatus(const char* label) {
  lcd.setCursor(0, 1);
  lcd.print("Cmd: ");
  lcd.print(label);
  lcd.print("        ");
}

void setup() {
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  Stop();

  btSerial.begin(9600);
  lcd.begin(16, 2);
  lcd.print("Bluetooth Ready");
  showStatus("STOP");
}

void loop() {
  if (btSerial.available() > 0) {
    char cmd = btSerial.read();
    switch (cmd) {
      case 'F': case 'f':
        setLeft(DRIVE_PWM);  setRight(DRIVE_PWM);  showStatus("FWD");  break;
      case 'B': case 'b':
        setLeft(-DRIVE_PWM); setRight(-DRIVE_PWM); showStatus("REV");  break;
      case 'L': case 'l':
        setLeft(-TURN_PWM);  setRight(TURN_PWM);   showStatus("LEFT"); break;
      case 'R': case 'r':
        setLeft(TURN_PWM);   setRight(-TURN_PWM);  showStatus("RGHT"); break;
      case 'S': case 's':
        Stop(); showStatus("STOP"); break;
      default:
        break;
    }
  }
}

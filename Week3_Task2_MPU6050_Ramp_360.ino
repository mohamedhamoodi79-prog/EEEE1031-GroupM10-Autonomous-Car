// Week3_Task2_MPU6050_Ramp_360.ino
// Group M10 (ID: 20806482) — EEEE1031 Project Week 3 (Task II: Ramp Climb, Angle & 360 Spin)
// MPU-6050 I2C Wiring: SDA=A4, SCL=A5 (Address 0x68, IR sensors disconnected)

#include <Wire.h>
#include <LiquidCrystal.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

const int MPU_ADDR = 0x68;

const int ENA = 3,  IN1 = 12, IN2 = 13;
const int ENB = 11, IN3 = A1, IN4 = A2;

const bool INVERT_RIGHT_MOTOR = false;
const bool INVERT_LEFT_MOTOR  = true;

// Asymmetric climbing PWM to counter leftward ramp slide
const int CLIMB_LEFT_PWM  = 220;
const int CLIMB_RIGHT_PWM = 190;
const int SPIN_PWM        = 200;

const float RAMP_DETECT_DEG = 12.0;
const float LEVEL_EXIT_DEG  = 4.0;
const unsigned long TOP_PAUSE_MS = 4000;

enum RampState { APPROACH, CLIMBING, TOP_PAUSE, SPIN_360, DONE };
RampState state = APPROACH;

float gzBias   = 0.0;
float maxPitch = 0.0;
float yawAngle = 0.0;

unsigned long prevUs      = 0;
unsigned long pauseStart  = 0;
unsigned long lastLCD     = 0;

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

void readMPU(float &pitchDeg, float &gzDegPerSec) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14, true);

  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();
  for (int i = 0; i < 6; i++) Wire.read(); // Skip Temp, gx, gy
  int16_t gz = (Wire.read() << 8) | Wire.read();

  pitchDeg = fabs(atan2((float)ax, sqrt((float)ay * ay + (float)az * az)) * 57.2958);
  gzDegPerSec = ((float)gz / 131.0) - gzBias;
}

void calibrateGyroZ() {
  long sum = 0;
  for (int i = 0; i < 200; i++) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x47); // GYRO_ZOUT_H
    Wire.endTransmission(false);
    Wire.requestFrom(MPU_ADDR, 2, true);
    int16_t gz = (Wire.read() << 8) | Wire.read();
    sum += gz;
    delay(3);
  }
  gzBias = (sum / 200.0) / 131.0;
}

void setup() {
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  Stop();

  Wire.begin();
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B); // PWR_MGMT_1
  Wire.write(0x00); // Wake MPU-6050
  Wire.endTransmission(true);

  lcd.begin(16, 2);
  lcd.print("Calibrating IMU");
  calibrateGyroZ();

  lcd.clear();
  lcd.print("Ramp Angle:");
  prevUs = micros();
}

void loop() {
  unsigned long nowUs = micros();
  float dtSec = (nowUs - prevUs) / 1000000.0;
  prevUs = nowUs;

  float pitchDeg = 0.0, gzRate = 0.0;
  readMPU(pitchDeg, gzRate);

  switch (state) {
    case APPROACH:
      setLeft(CLIMB_LEFT_PWM);
      setRight(CLIMB_RIGHT_PWM);
      if (pitchDeg >= RAMP_DETECT_DEG) {
        maxPitch = pitchDeg;
        state = CLIMBING;
      }
      break;

    case CLIMBING:
      setLeft(CLIMB_LEFT_PWM);
      setRight(CLIMB_RIGHT_PWM);
      if (pitchDeg > maxPitch) maxPitch = pitchDeg;
      if (pitchDeg <= LEVEL_EXIT_DEG) {
        Stop();
        pauseStart = millis();
        state = TOP_PAUSE;
      }
      break;

    case TOP_PAUSE:
      Stop();
      if (millis() - pauseStart >= TOP_PAUSE_MS) {
        yawAngle = 0.0;
        state = SPIN_360;
      }
      break;

    case SPIN_360:
      setLeft(SPIN_PWM);
      setRight(-SPIN_PWM);
      yawAngle += gzRate * dtSec;
      if (fabs(yawAngle) >= 360.0) {
        Stop();
        state = DONE;
      }
      break;

    case DONE:
      Stop();
      break;
  }

  if (millis() - lastLCD >= 200) {
    lastLCD = millis();
    lcd.setCursor(0, 0);
    lcd.print("Ramp Angle:     ");
    lcd.setCursor(0, 1);
    lcd.print(maxPitch, 1);
    lcd.print((char)223); // Degree symbol
    lcd.print("       ");
  }
  delay(5);
}

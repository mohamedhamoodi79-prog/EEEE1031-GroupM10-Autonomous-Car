// Week3_Task1_LineFollower_100cmStop.ino
// Group M10 (ID: 20806482) — EEEE1031 Project Week 3, Task I
// Hardware Pinout:
//   1602 LCD Shield : RS=D8, EN=D9, D4-D7=D4-D7 (D10 backlight, A0 buttons untouched)
//   Right Motors    : ENA=D3 (PWM), IN1=D12, IN2=D13
//   Left Motors     : ENB=D11 (PWM), IN3=A1, IN4=A2
//   IR Line Sensors : Left Veroboard=A3, Right MH-Series=A4

#include <LiquidCrystal.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// Sensor pins
const int SENSOR_LEFT  = A3;
const int SENSOR_RIGHT = A4;

// Channel A = RIGHT motors (OUT1 / OUT2)
const int ENA = 3;
const int IN1 = 12;
const int IN2 = 13;

// Channel B = LEFT motors (OUT3 / OUT4)
const int ENB = 11;
const int IN3 = A1;
const int IN4 = A2;

// Tuned PWM speeds for freshly charged 2x 18650 batteries (~8.4 V)
int M1_Speed            = 85;   // Forward speed, right motors
int M2_Speed            = 85;   // Forward speed, left motors
int LeftRotationSpeed   = 180;  // Curve correction pivot speed
int RightRotationSpeed  = 180;  // Curve correction pivot speed
int SearchRotationSpeed = 230;  // High-torque 90-degree turn speed

// Motor direction flags
const bool INVERT_RIGHT_MOTOR = false;
const bool INVERT_LEFT_MOTOR  = true;

// Hybrid IR sensor polarities (verified via 4-case LCD test):
//   Left Veroboard (A3): HIGH = White, LOW  = Black -> INVERT_LEFT  = false
//   Right MH-Series (A4): LOW = White, HIGH = Black -> INVERT_RIGHT = true
const int  LIT_LEVEL    = HIGH;
const bool INVERT_LEFT  = false;
const bool INVERT_RIGHT = true;

// 90-degree corner and end-of-track T-bar timings (ms)
const unsigned long CORNER_BRAKE_MS   = 0;
const unsigned long SHARP_HOLD_MS     = 120;
const unsigned long TURN_90_EXTRA_MS  = 220;
const unsigned long FINISH_CONFIRM_MS = 45;

// Tracking state
int  lastDir      = 1;     // -1 = Left, +1 = Right
bool hasSeenWhite = false; // Prevents locking DONE when powered on in mid-air
bool finished     = false; // Locks motors permanently on finish T-bar
const char* modeTag = "WAIT";

bool wasStraight             = true;
bool sharpCorner             = false;
unsigned long turnStart      = 0;
unsigned long bothBlackSince = 0;
unsigned long lastPrint      = 0;
unsigned long lastLCD        = 0;

// PWM-velocity odometry model
const float V_MAX_CM_S = 40.0;
const int   DEADBAND   = 40;
const float TAU_MS     = 150.0;
const unsigned long FREEZE_AFTER_STOP_MS = 1000;

int   cmdLeft    = 0;
int   cmdRight   = 0;
float vLeft      = 0;
float vRight     = 0;
float distanceCm = 0;

unsigned long lastOdoMs     = 0;
bool started                = false;
bool frozen                 = false;
unsigned long startMs       = 0;
unsigned long stopSince     = 0;
unsigned long freezeAt      = 0;
unsigned long frozenElapsed = 0;

// Planned timed stop: 100 cm for 3 seconds (Group M10 — Even)
const float STOP_AT_CM          = 100.0;
const unsigned long PAUSE_MS    = 3000;
const bool REPEAT_EVERY_100CM   = false;

float nextStopCm         = STOP_AT_CM;
bool pausing             = false;
bool pauseFinished       = false;
unsigned long pauseStart = 0;

// Kick-start parameters to overcome 4WD static friction at low straight PWM
const int KICK_SPEED        = 150;
const unsigned long KICK_MS = 80;
bool moving                 = false;

bool readLeftLit() {
  return (digitalRead(SENSOR_LEFT) == LIT_LEVEL) != INVERT_LEFT;
}

bool readRightLit() {
  return (digitalRead(SENSOR_RIGHT) == LIT_LEVEL) != INVERT_RIGHT;
}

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

  bool driving = (cmdLeft != 0 || cmdRight != 0);
  if (driving) {
    if (!started) {
      started = true;
      startMs = lastOdoMs;
    }
    if (frozen) {
      frozen = false;
      startMs += now - freezeAt;
    }
    stopSince = 0;
  } else if (started && !frozen) {
    if (stopSince == 0) {
      stopSince = lastOdoMs;
    } else if (now - stopSince >= FREEZE_AFTER_STOP_MS) {
      frozen = true;
      freezeAt = stopSince;
      frozenElapsed = stopSince - startMs;
    }
  }

  lastOdoMs = now;
}

unsigned long elapsedMs() {
  if (!started) return 0;
  if (frozen) return frozenElapsed;
  return millis() - startMs;
}

void showLCD(bool leftLit, bool rightLit) {
  lcd.setCursor(0, 0);
  lcd.print("T:");
  lcd.print(elapsedMs() / 1000.0, 1);
  lcd.print("s   ");
  lcd.setCursor(9, 0);
  lcd.print("L:");
  lcd.print(leftLit ? "W" : "B");
  lcd.print(" R:");
  lcd.print(rightLit ? "W" : "B");

  lcd.setCursor(0, 1);
  lcd.print("D:");
  lcd.print(distanceCm, 1);
  lcd.print("cm    ");
  lcd.setCursor(12, 1);
  lcd.print(modeTag);
}

void setRight(int speed) {
  cmdRight = speed;
  int pwm = abs(speed);
  if (pwm == 0) {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, 0);
    return;
  }
  bool fwd = (speed > 0);
  if (INVERT_RIGHT_MOTOR) fwd = !fwd;
  digitalWrite(IN1, fwd ? HIGH : LOW);
  digitalWrite(IN2, fwd ? LOW : HIGH);
  analogWrite(ENA, pwm);
}

void setLeft(int speed) {
  cmdLeft = speed;
  int pwm = abs(speed);
  if (pwm == 0) {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, 0);
    return;
  }
  bool fwd = (speed > 0);
  if (INVERT_LEFT_MOTOR) fwd = !fwd;
  digitalWrite(IN3, fwd ? HIGH : LOW);
  digitalWrite(IN4, fwd ? LOW : HIGH);
  analogWrite(ENB, pwm);
}

void forward() {
  if (!moving) {
    setRight(KICK_SPEED);
    setLeft(KICK_SPEED);
    delay(KICK_MS);
    updateOdometry();
    moving = true;
  }
  setRight(M1_Speed);
  setLeft(M2_Speed);
}

void pivotLeft(int spd) {
  moving = true;
  setLeft(-spd);
  setRight(spd);
}

void pivotRight(int spd) {
  moving = true;
  setRight(-spd);
  setLeft(spd);
}

void pivotByDir(int dir, int spd) {
  if (dir < 0) pivotLeft(spd);
  else         pivotRight(spd);
}

void Stop() {
  moving = false;
  cmdLeft = 0;
  cmdRight = 0;
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

// Short-circuit active brake to stop forward coasting on 90-degree turns and finish T-bar
void activeBrake(unsigned long ms) {
  if (ms == 0) return;
  moving = false;
  cmdLeft = 0;
  cmdRight = 0;
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, HIGH);
  analogWrite(ENA, 255);
  analogWrite(ENB, 255);
  delay(ms);
  updateOdometry();
}

void finish90Turn(int dir) {
  modeTag = "90  ";
  pivotByDir(dir, SearchRotationSpeed);
  unsigned long tStart = millis();
  while (millis() - tStart < TURN_90_EXTRA_MS) {
    updateOdometry();
    bool turningSideBlack = (dir < 0) ? !readLeftLit() : !readRightLit();
    if (turningSideBlack && (millis() - tStart >= 60)) {
      break;
    }
    delay(2);
  }
  activeBrake(25);
}

void setup() {
  Serial.begin(9600);

  pinMode(SENSOR_RIGHT, INPUT);
  pinMode(SENSOR_LEFT, INPUT);

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  Stop();

  lcd.begin(16, 2);
  lcd.print("Line Follower");
  lcd.setCursor(0, 1);
  lcd.print("Starting...");
  delay(1500);

  lcd.clear();
  lastOdoMs = millis();
}

void loop() {
  if (finished) {
    Stop();
    delay(50);
    return;
  }

  updateOdometry();

  bool leftLit  = readLeftLit();
  bool rightLit = readRightLit();

  if (leftLit || rightLit) {
    bothBlackSince = 0;
  }

  // Planned 100 cm timed stop (3 seconds)
  if (!pausing && !pauseFinished && distanceCm >= nextStopCm) {
    activeBrake(60);
    Stop();
    pausing = true;
    pauseStart = millis();
    modeTag = "WAIT";
    showLCD(leftLit, rightLit);
  }

  if (pausing) {
    modeTag = "WAIT";
    Stop();
    if (millis() - pauseStart >= PAUSE_MS) {
      pausing = false;
      if (REPEAT_EVERY_100CM) {
        nextStopCm += STOP_AT_CM;
      } else {
        pauseFinished = true;
      }
    }
  } else if (leftLit && rightLit) {
    hasSeenWhite = true;
    if (sharpCorner) {
      sharpCorner = false;
      wasStraight = false;
      finish90Turn(lastDir);
    } else {
      wasStraight = true;
      modeTag = "RUN ";
      forward();
    }
  } else if (!leftLit && rightLit) {
    hasSeenWhite = true;
    if (wasStraight || lastDir != -1) {
      activeBrake(CORNER_BRAKE_MS);
      turnStart = millis();
      sharpCorner = false;
      wasStraight = false;
    }
    lastDir = -1;
    if (!sharpCorner && millis() - turnStart >= SHARP_HOLD_MS) {
      sharpCorner = true;
      activeBrake(45);
      modeTag = "90 L";
    }
    if (sharpCorner) {
      pivotLeft(SearchRotationSpeed);
    } else {
      modeTag = "LEFT";
      pivotLeft(LeftRotationSpeed);
    }
  } else if (leftLit && !rightLit) {
    hasSeenWhite = true;
    if (wasStraight || lastDir != 1) {
      activeBrake(CORNER_BRAKE_MS);
      turnStart = millis();
      sharpCorner = false;
      wasStraight = false;
    }
    lastDir = 1;
    if (!sharpCorner && millis() - turnStart >= SHARP_HOLD_MS) {
      sharpCorner = true;
      activeBrake(45);
      modeTag = "90 R";
    }
    if (sharpCorner) {
      pivotRight(SearchRotationSpeed);
    } else {
      modeTag = "RGHT";
      pivotRight(RightRotationSpeed);
    }
  } else {
    // Both sensors read black (L:B R:B) -> confirm and lock stopped on finish T-bar
    wasStraight = false;
    sharpCorner = false;
    if (!hasSeenWhite) {
      modeTag = "WAIT";
      Stop();
    } else {
      if (bothBlackSince == 0) {
        bothBlackSince = millis();
      }
      if (millis() - bothBlackSince >= FINISH_CONFIRM_MS) {
        activeBrake(80);
        Stop();
        if (started && !frozen) {
          frozen = true;
          frozenElapsed = millis() - startMs;
        }
        finished = true;
        modeTag = "DONE";
        showLCD(false, false);
        return;
      }
    }
  }

  if (millis() - lastLCD >= 200) {
    lastLCD = millis();
    showLCD(leftLit, rightLit);
  }

  if (millis() - lastPrint >= 300) {
    lastPrint = millis();
    Serial.print("LEFT ");
    Serial.print(leftLit ? "LIT(W)" : "OFF(B)");
    Serial.print(" | RIGHT ");
    Serial.println(rightLit ? "LIT(W)" : "OFF(B)");
  }

  delay(2);
}

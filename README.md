# EEEE1031-GroupM10-Autonomous-Car
# EEEE1031 Autonomous 4WD Line-Following Robot Car (Group M10)

**Student:** Mohamed Esam Mohamed Bakheet (ID: 20806482)  
**Module:** EEEE1031 Mechatronic Engineering Construction Project (2026/2027)  
**Platform:** Arduino Uno, L298N Dual H-Bridge, 1602 LCD Keypad Shield, 2x 18650 Li-ion Pack

## Hardware Pin Allocation
- **1602 LCD Keypad Shield:** RS=D8, EN=D9, D4–D7=D4–D7 (D10, A0 reserved)
- **L298N Right Motors:** ENA=D3 (PWM), IN1=D12, IN2=D13
- **L298N Left Motors:** ENB=D11 (PWM), IN3=A1, IN4=A2
- **Task I (IR Line Sensors):** Left Veroboard=A3*, Right MH-Series=A4*
- **Task II (MPU-6050 IMU):** SDA=A4*, SCL=A5* (I2C 0x68)
- **Task III (HC-SR04 Ultrasonic):** Trig=D2*, Echo=A5*
- **Task IV (HC-05 Bluetooth):** TXD->A3* (RX), RXD<-A5* (TX via 1k/2k divider)

*\*Shared free pins (D2, A3, A4, A5) were rewired between sequential Project Week 3 tasks.*

## Project Sketches
- `Week1_StraightDrive_LCD.ino` — 10.0 s straight drive with open-loop PWM drift trimming (155/130) and LCD timer
- `Week2_LCD_DistanceDisplay.ino` — 1602 LCD live time and PWM-odometry distance display
- `Week2_TrackChallenge1_LineFollower.ino` — Dual-Veroboard IR line follower for Track Challenge 1
- `Week3_Task1_LineFollower_100cmStop.ino` — Final hybrid IR line follower with polarity correction, 100 cm 3 s pause, 90° active braking, and permanent T-bar stop
- `Week3_Task2_MPU6050_Ramp_360.ino` — MPU-6050 ramp climb, 26.3° peak pitch display, 4 s top pause, and 360° gyro spin
- `Week3_Task3_HCSR04_ObstacleStop.ino` — HC-SR04 ultrasonic obstacle stop (~8 cm)
- `Week3_Task4_HC05_BluetoothRC.ino` — HC-05 Bluetooth remote driving interface

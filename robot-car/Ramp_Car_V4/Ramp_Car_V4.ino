#include <LiquidCrystal.h>
#include <Wire.h>

// LCD keypad shield: RS, E, D4, D5, D6, D7
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// =====================================================================
//  PROJECT WEEK 3 SETTINGS
// =====================================================================
const int GROUP_NUMBER = 15;                 // <<< CHANGE THIS to your group number
// Even group = stop 3 s, odd group = stop 2 s
const unsigned long STOP_SECONDS = (GROUP_NUMBER % 2 == 0) ? 3UL : 2UL;

const bool  USE_RAMP = true;                // true : ramp first, then the X0 cm distance is counted from the top of the ramp
                                            // false: Task I only, the X0 cm distance is counted from the start
const bool  FINISH_ON_CROSS_LINE = true;    // after the timed stop, a line across both sensors ends the run
const float COAST_CM = 0.0;                 // stop this many cm early to allow for coasting (tune while testing)
const int   MIN_TARGET_CM = 10;
const int   MAX_TARGET_CM = 500;

// =====================================================================
//  PIN MAP (Arduino Uno + DFRobot LCD keypad shield)
//    D0  HC-05 TXD -> Uno RX (receive only)      D1  ultrasonic Trig+Echo (one pin)
//    D2  left encoder                             D3  IN3 (right motor PWM = speed)
//    D4-D9 LCD (shield)                           D10 not used (backlight, not reachable)
//    D11 IN1 (left motor PWM = speed)             D12 left line sensor    D13 right line sensor
//    A0  shield buttons                           A1  right encoder
//    A2  IN4 (right direction)                    A3  IN2 (left direction)
//    (L298N ENA and ENB jumper caps FITTED = always enabled; no NOT gate needed)
//    A4  MPU-6050 SDA                             A5  MPU-6050 SCL
// =====================================================================

// ---- L298N motor driver pins ----
// "Left" and "right" match the REAL sides of the car (confirmed with the side test).
// ENA and ENB jumper caps are FITTED (channels always enabled). Each side uses two pins:
// one PWM pin for speed on the first input, one plain pin for direction on the second input.
const int IN1 = 11;               // LEFT motors: speed (PWM)  -> L298N IN1
const int IN2 = A3;               // LEFT motors: direction    -> L298N IN2
const int IN3 = 3;                // RIGHT motors: speed (PWM) -> L298N IN3
const int IN4 = A2;               // RIGHT motors: direction   -> L298N IN4
// If a side runs BACKWARDS when it should go forward, flip its flag (true <-> false)
const bool LEFT_INVERT  = true;
const bool RIGHT_INVERT = true;
const int LEFT_SPEED  = 78;       // left cruising speed (0-255). The left motors run faster, so trim them down
const int RIGHT_SPEED = 93;       // right cruising speed (0-255)

// ---- IR line sensor circuits (digital outputs) ----
const int LEFT_SENSOR  = 12;      // left circuit's digital output
const int RIGHT_SENSOR = 13;      // right circuit's digital output
const int DETECTED     = LOW;     // output level when a line is detected
const bool SHOW_SENSOR_STATUS = true;   // true = show L/R indicators on the LCD, false = hide them

// ---- Ultrasonic sensor (HC-SR04, Trig and Echo joined: Trig to pin, Echo to pin through 1k) ----
const int SONAR_PIN = 1;                       // D1 (TX pin, released in setup())
const unsigned long SONAR_TIMEOUT_US = 6000UL; // about 1 m; also limits how long each ping blocks the loop
const unsigned long SONAR_INTERVAL_MS = 60;    // time between pings

// ---- Obstacle response (Task III) ----
const bool OBSTACLE_ENABLED = true;
const int  OBSTACLE_STOP_CM = 12;              // closer than this: stop and wait until the way is clear
const int  OBSTACLE_CLEAR_MARGIN_CM = 5;      // must be this much beyond the stop distance before moving again
const int  OBSTACLE_SLOW_CM = 30;              // closer than this: slow down
const int  OBSTACLE_SLOW_PERCENT = 60;        // speed while slowed, as % of normal
const float OBSTACLE_IGNORE_TILT_DEG = 5.0;   // ignore the sensor while on a slope (it would see the ramp surface)

// ---- Turning tuning ----
// TEST SWITCH: true  = inside wheels may reverse (negative speeds below are used)
//              false = any negative inside speed is replaced by 0 (wheel stops instead of reversing)
const bool ALLOW_REVERSE = true;
const int INSIDE_TURN_SPEED_RIGHT = -195;  // (PID off) right wheels as the inside wheels
const int INSIDE_TURN_SPEED_LEFT  = -180;  // (PID off) left wheels as the inside wheels
const int OUTSIDE_TURN_PERCENT = 100;      // outside wheels' speed during a turn, as % of normal
const unsigned long TURN_HOLD_MS = 180;    // keep turning this long after the line is no longer seen

// ---- PID line following (advanced option) ----
// Error: -1 = line on the LEFT sensor (steer left), 0 = line between sensors, +1 = line on the RIGHT sensor (steer right).
// Tune like the lecture says: P only first -> add D if it wobbles -> add I if it stays slightly off the line.
// Change ONE number at a time.   KP = 270 gives about the same turning as the old on/off steering.
const bool  USE_PID = false;               // false = last week's on/off steering (default), true = PID steering
const float KP = 250.0;
const float KI = 0.0;
const float KD = 0.0;
const float I_TERM_MAX = 100.0;            // limit on the integral term (anti-windup)
const float D_FILTER = 0.3;                // smoothing of the error used by the D term (0-1, smaller = smoother)
const unsigned long PID_INTERVAL_MS = 10;

// ---- Ramp (Task II) ----
const float RAMP_ENTER_DEG = 8.0;          // tilt above this (for RAMP_ENTER_CONFIRM_MS) = climbing
const unsigned long RAMP_ENTER_CONFIRM_MS = 100;
const float RAMP_TOP_DEG = 4.0;            // tilt back below this (for RAMP_TOP_CONFIRM_MS) = at the top
const unsigned long RAMP_TOP_CONFIRM_MS = 200;
const int CLIMB_SPEED_PERCENT = 150;       // extra speed while climbing (the ramp needs more torque)
const unsigned long TOP_STOP_SECONDS = 4;  // stop at the top of the ramp for 4 s, then rotate 360 degrees
const int SPIN_LEFT_SPEED  = 110;          // spin in place (left wheels forward, right wheels reverse)
const int SPIN_RIGHT_SPEED = 130;
const float SPIN_MARGIN_DEG = 20.0;        // stop this many degrees early to allow for coasting
const unsigned long SPIN_TIMEOUT_MS = 8000;// safety: give up the spin after this long
const bool SPIN_TEST = false;              // true: SELECT only runs the 360 spin (on flat ground) and stops, for tuning

// ---- MPU-6050 (tilt sensor, I2C on A4/A5) ----
const byte  MPU_ADDR = 0x68;               // 0x68 = AD0 not connected, 0x69 = AD0 to 3.3 V
// Chip orientation. Find these with mpu_diagnostic.ino (axis numbers: 0 = X, 1 = Y, 2 = Z)
const int   FWD_AXIS = 0;                  // chip axis that points along the car (front or back)
const int   FWD_SIGN = 1;                  // +1 if that axis points to the FRONT of the car, -1 if it points to the BACK
const int   UP_AXIS  = 2;                  // chip axis that points up/down when the car is flat (reads about +-1 g)
const int   UP_SIGN  = 1;                  // +1 if it reads +1 g when the car is flat, -1 if it reads -1 g
const float YAW_SCALE = 1.0;               // spin correction: real angle / angle the gyro reports (see notes)
const float TILT_FILTER = 0.1;             // smoothing of the tilt angle (0-1, smaller = smoother)
const float GYRO_SCALE = 65.5;             // LSB per deg/s at the +/-500 deg/s range
const float GYRO_DEADBAND_DPS = 0.3;       // ignore tiny gyro noise when integrating the turn angle
const unsigned long IMU_INTERVAL_MS = 10;
const int CAL_SAMPLES = 200;               // power-up calibration samples (keep the car still and flat)

// ---- Bluetooth (HC-05 on hardware serial, Task IV) ----
// Works with the phone app's two protocols:
//  1) Single characters: F forward, B back, L spin left, R spin right, S stop,
//     G forward-left, H forward-right, I back-left, J back-right,
//     1-4 speed buttons (PWM 65 / 130 / 195 / 255), Y U u V v W w X x Z = horn and light buttons (no spare pins, ignored)
//  2) Joystick string "F50R30": F/B, speed 00-99, L/R, steering angle 00-99 (ends with a newline or a short pause)
const unsigned long BT_TIMEOUT_MS = 0;     // >0: stop if no command arrives for this long (0 = off)
const int BT_ACCEL_STEP = 8;               // PWM change per slew step: smaller = smoother start/stop
const unsigned long BT_SLEW_INTERVAL_MS = 10;
const unsigned long BT_FRAME_GAP_MS = 20;  // characters closer together than this belong to the same command
const int BT_STEER_FULL_ANGLE = 45;        // joystick steering angle that gives the sharpest turn (inside wheels at full reverse)

// ---- Wheel encoders (LM393 slot sensors on the back wheels) ----
const int LEFT_ENCODER  = 2;      // D2 = hardware interrupt INT0
const int RIGHT_ENCODER = A1;     // A1 = pin-change interrupt (PCINT9)
const int   SLOTS_PER_DISC    = 20;    // CHECK: number of slits in ONE disc
const float WHEEL_DIAMETER_CM = 6.5;   // CHECK: measure your wheel, then calibrate
const float CM_PER_PULSE = PI * WHEEL_DIAMETER_CM / SLOTS_PER_DISC;
const unsigned long MIN_PULSE_US = 500;  // ignore pulses closer together than this (noise filter)

// ---- Buttons ----
const unsigned long BUTTON_GAP_MS = 60;  // minimum time between accepted presses (debounce)

// Declaration of buttons and states
enum Button { NONE, RIGHT, UP, DOWN, LEFT, SELECT };
enum State  { SETTING, RUNNING, PAUSED, FINISHED, BLUETOOTH };
enum Phase  { P_APPROACH, P_CLIMB, P_TOP_STOP, P_SPIN, P_TO_TARGET, P_TIMED_STOP, P_CONTINUE };

State  state      = SETTING;
Phase  phase      = P_TO_TARGET;
Button lastButton = NONE;
unsigned long lastPressMs = 0;

int  targetCm = 100;               // target distance X0 (multiples of 10 cm)
bool btMode   = false;             // false = AUTO run, true = Bluetooth control

// Run clock (counts UP from zero, includes the stops)
unsigned long elapsedMs  = 0;
unsigned long lastTickMs = 0;

unsigned long stopUntil    = 0;    // end of the timed stop
unsigned long topStopUntil = 0;    // end of the stop at the top of the ramp
unsigned long spinStartMs  = 0;
unsigned long pauseStartMs = 0;

unsigned long lastDisplayDraw = 0;
char status[10] = "";              // text shown on the bottom row (max 9 characters)

// Steering / PID state
int turnDir = 0;                   // 0 = straight, +1 = turning right, -1 = turning left
unsigned long turnUntil = 0;
float integral = 0, errFilt = 0, lastErrFilt = 0, pidOut = 0;
unsigned long lastPidMs = 0;

// MPU-6050 state
bool  mpuOk = false;
float tiltOffset = 0;              // pitch measured at power-up (car flat), subtracted
float gyroZBias  = 0;
float tiltDeg = 0;                 // filtered ramp angle, uphill = positive
float yawDeg  = 0;                 // integrated turn angle
unsigned long lastImuUs = 0;

// Ramp state
float rampAngle = 0;
bool  rampDone  = false;
bool  rampTimerOn = false, topTimerOn = false;
unsigned long rampSince = 0, topSince = 0;
float spinStartYaw = 0;

// Obstacle state
bool obstacleStop = false, obstacleSlow = false, obstacleHold = false;
byte stopHits = 0;
long lastObstacleCm = 999;
unsigned long lastPingMs = 0;

// Bluetooth state
char btCmd = 'S';
int  btPercent = 150;
unsigned long btLastRx = 0, lastSlewMs = 0;
int curLeft = 0, curRight = 0;
char btBuf[10];                    // characters received for the command being read
byte btLen = 0;
unsigned long btLastCharMs = 0;
bool btJoy = false;                // true while a joystick command is in control
int  btJoyL = 0, btJoyR = 0;       // joystick target speeds (signed PWM)

// Encoder pulse counters (changed inside interrupts, so volatile)
// Signed: a wheel being driven in reverse counts backwards
volatile long leftPulses  = 0;
volatile long rightPulses = 0;
volatile unsigned long lastLeftUs  = 0;
volatile unsigned long lastRightUs = 0;
volatile bool leftReversing  = false;
volatile bool rightReversing = false;

// ---------- Encoder interrupts ----------
// Left encoder: runs on every rising edge at D2 (one per slot)
void leftEncoderISR() {
  unsigned long now = micros();
  if (now - lastLeftUs >= MIN_PULSE_US) {
    if (leftReversing) leftPulses--; else leftPulses++;
    lastLeftUs = now;
  }
}

// Right encoder: runs on any change of A1, so count rising edges only
ISR(PCINT1_vect) {
  static bool lastLevel = false;
  bool level = digitalRead(RIGHT_ENCODER);
  if (level && !lastLevel) {
    unsigned long now = micros();
    if (now - lastRightUs >= MIN_PULSE_US) {
      if (rightReversing) rightPulses--; else rightPulses++;   // counts backwards when reversing, like the left
      lastRightUs = now;
    }
  }
  lastLevel = level;
}

void resetDistance() {
  noInterrupts();
  leftPulses  = 0;
  rightPulses = 0;
  interrupts();
}

// Distance travelled by the centre of the car, in cm (average of both wheels)
float readDistanceCm() {
  noInterrupts();                      // copy both counters without an interrupt changing them
  long l = leftPulses;
  long r = rightPulses;
  interrupts();
  float avgPulses = (l + r) / 2.0;
  return avgPulses * CM_PER_PULSE;
}

// ---------- Motor control ----------
// Speed from -255 (full reverse) to +255 (full forward)
// Forward : direction pin LOW,  PWM = speed
// Reverse : direction pin HIGH, PWM inverted (255 - |speed|); the HIGH/HIGH part of each cycle just brakes
// Stopped : both inputs LOW (brake)
void setLeftMotors(int speed) {
  speed = constrain(speed, -255, 255);
  leftReversing = (speed < 0);                 // the car's own direction (used by the encoder)
  int drive = LEFT_INVERT ? -speed : speed;    // what is actually sent to the L298N
  if (drive >= 0) {
    digitalWrite(IN2, LOW);
    analogWrite(IN1, drive);
  } else {
    digitalWrite(IN2, HIGH);
    analogWrite(IN1, 255 + drive);
  }
}

void setRightMotors(int speed) {
  speed = constrain(speed, -255, 255);
  rightReversing = (speed < 0);
  int drive = RIGHT_INVERT ? -speed : speed;
  if (drive >= 0) {
    digitalWrite(IN4, LOW);
    analogWrite(IN3, drive);
  } else {
    digitalWrite(IN4, HIGH);
    analogWrite(IN3, 255 + drive);
  }
}

void stopMotors() {
  analogWrite(IN1, 0);
  analogWrite(IN3, 0);
  digitalWrite(IN2, LOW);
  digitalWrite(IN4, LOW);
  leftReversing  = false;
  rightReversing = false;
  curLeft  = 0;
  curRight = 0;
}

// ---------- Status text ----------
void setStatus(const char* s) {
  strncpy(status, s, sizeof(status) - 1);
  status[sizeof(status) - 1] = '\0';
}

// ---------- MPU-6050 (tilt + turn angle) ----------
int16_t read16() {
  int16_t hi = Wire.read();            // read the two bytes in order (hi first)
  int16_t lo = Wire.read();
  return (hi << 8) | lo;
}

bool initMpu() {
  Wire.begin();
  Wire.setClock(400000);
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);     // never wait more than 3 ms on the bus (resets it instead of freezing)
#endif
  Wire.beginTransmission(MPU_ADDR);    // wake the chip up
  Wire.write(0x6B);
  Wire.write(0x00);
  if (Wire.endTransmission() != 0) return false;
  Wire.beginTransmission(MPU_ADDR);    // low-pass filter about 44 Hz (cuts motor vibration)
  Wire.write(0x1A);
  Wire.write(0x03);
  Wire.endTransmission();
  Wire.beginTransmission(MPU_ADDR);    // gyro range +/-500 deg/s
  Wire.write(0x1B);
  Wire.write(0x08);
  Wire.endTransmission();
  return true;                         // accelerometer stays at +/-2 g
}

// Reads all three accelerometer axes (a) and all three gyro axes (g)
bool readMpu(int16_t a[3], int16_t g[3]) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)14, (uint8_t)true) != 14) return false;
  for (int i = 0; i < 3; i++) a[i] = read16();
  read16();                            // temperature (not needed)
  for (int i = 0; i < 3; i++) g[i] = read16();
  return true;
}

// Ramp angle in degrees, uphill = positive.
// Uses only the "forward" and "up" accelerometer axes, so rolling sideways does not change it.
float accelPitchDeg(int16_t a[3]) {
  float f = FWD_SIGN * (float)a[FWD_AXIS];
  float u = UP_SIGN  * (float)a[UP_AXIS];
  return atan2(f, u) * 180.0 / PI;
}

// Keep the car still and flat while this runs (about 1 second)
// Returns false if the chip does not answer, so the car never gets stuck here
bool calibrateMpu() {
  float sumRate = 0, sumPitch = 0;
  int n = 0, fails = 0;
  for (int i = 0; i < CAL_SAMPLES; i++) {
    int16_t a[3], g[3];
    if (readMpu(a, g)) {
      sumRate  += g[UP_AXIS] / GYRO_SCALE;     // spinning the car turns the chip about its "up" axis
      sumPitch += accelPitchDeg(a);
      n++;
    } else if (++fails >= 5) {
      return false;                            // chip not answering: give up
    }
    delay(5);
  }
  if (n < CAL_SAMPLES / 2) return false;
  gyroZBias  = sumRate / n;
  tiltOffset = sumPitch / n;
  tiltDeg = 0;
  yawDeg  = 0;
  return true;
}

// Called every loop; reads the chip every IMU_INTERVAL_MS
void updateImu() {
  if (!mpuOk) return;
  unsigned long nowUs = micros();
  if (nowUs - lastImuUs < IMU_INTERVAL_MS * 1000UL) return;
  float dt = (nowUs - lastImuUs) / 1000000.0;
  lastImuUs = nowUs;

  int16_t a[3], g[3];
  if (!readMpu(a, g)) return;

  float pitch = accelPitchDeg(a) - tiltOffset;
  tiltDeg += TILT_FILTER * (pitch - tiltDeg);          // ramp angle (low-pass filtered)

  float rate = g[UP_AXIS] / GYRO_SCALE - gyroZBias;    // turn rate of the car, deg/s
  if (fabs(rate) > GYRO_DEADBAND_DPS) yawDeg += rate * dt * YAW_SCALE;
}

// ---------- Ultrasonic sensor (one pin) ----------
// Returns the distance in cm, or 0 if no echo came back in time
long readSonarCm() {
  pinMode(SONAR_PIN, OUTPUT);
  digitalWrite(SONAR_PIN, LOW);
  delayMicroseconds(3);
  digitalWrite(SONAR_PIN, HIGH);       // 10 us trigger pulse
  delayMicroseconds(10);
  digitalWrite(SONAR_PIN, LOW);
  pinMode(SONAR_PIN, INPUT);           // listen for the echo on the same pin
  unsigned long t = pulseIn(SONAR_PIN, HIGH, SONAR_TIMEOUT_US);
  if (t == 0) return 0;
  return (long)(t * 0.034 / 2.0);      // speed of sound 0.034 cm/us, there and back
}

void resetObstacle() {
  obstacleStop = false;
  obstacleSlow = false;
  obstacleHold = false;
  stopHits = 0;
  lastObstacleCm = 999;
}

void updateObstacle(bool allowed) {
  if (!allowed || fabs(tiltDeg) > OBSTACLE_IGNORE_TILT_DEG) {
    obstacleStop = false;
    obstacleSlow = false;
    stopHits = 0;
    return;
  }
  unsigned long now = millis();
  if (now - lastPingMs < SONAR_INTERVAL_MS) return;
  lastPingMs = now;

  long d = readSonarCm();
  if (d <= 0) d = 999;                 // no echo = nothing in range
  lastObstacleCm = d;

  if (d <= OBSTACLE_STOP_CM) {
    if (stopHits < 2) stopHits++;      // two readings in a row, so one stray echo does not stop the car
  } else if (d > OBSTACLE_STOP_CM + OBSTACLE_CLEAR_MARGIN_CM) {
    stopHits = 0;
  }
  obstacleStop = (stopHits >= 2);
  obstacleSlow = (d <= OBSTACLE_SLOW_CM);
}

// ---------- Line following ----------
void resetSteering() {
  turnDir = 0;
  integral = 0;
  errFilt = 0;
  lastErrFilt = 0;
  pidOut = 0;
  lastPidMs = millis();
}

void runPid() {
  unsigned long now = millis();
  if (now - lastPidMs < PID_INTERVAL_MS) return;       // PID runs at a fixed rate
  float dt = (now - lastPidMs) / 1000.0;
  lastPidMs = now;
  if (dt <= 0 || dt > 0.1) dt = PID_INTERVAL_MS / 1000.0;

  float e = turnDir;                                   // -1, 0 or +1 (held for TURN_HOLD_MS after the line is lost)
  errFilt += D_FILTER * (e - errFilt);

  if (turnDir == 0) {
    integral = 0;                                      // centred: forget the past
  } else {
    integral += e * dt;
    if (KI > 0) integral = constrain(integral, -I_TERM_MAX / KI, I_TERM_MAX / KI);
  }
  float deriv = (errFilt - lastErrFilt) / dt;
  lastErrFilt = errFilt;

  pidOut = KP * e + KI * integral + KD * deriv;        // + = steer right, - = steer left
}

// Chooses wheel speeds from the two line sensors.
// The line should stay BETWEEN the sensors:
//   left sensor sees the line  -> car has drifted right of the line -> turn LEFT
//   right sensor sees the line -> car has drifted left of the line  -> turn RIGHT
// percent = speed scaling (100 = normal)
void steer(bool leftHit, bool rightHit, int percent) {
  unsigned long now = millis();

  if (leftHit && rightHit) {           // line across both sensors: stop (same as last week)
    turnDir = 0;
    stopMotors();
    return;
  }

  if (leftHit)  { turnDir = -1; turnUntil = now + TURN_HOLD_MS; }   // turn LEFT
  if (rightHit) { turnDir = +1; turnUntil = now + TURN_HOLD_MS; }   // turn RIGHT

  // Straighten up only once neither sensor sees the line AND the hold time has passed
  if (turnDir != 0 && !leftHit && !rightHit && now >= turnUntil) turnDir = 0;

  int baseL = LEFT_SPEED  * percent / 100;
  int baseR = RIGHT_SPEED * percent / 100;
  int left  = baseL;
  int right = baseR;

  if (!USE_PID) {
    // Original on/off steering
    int insideRight = INSIDE_TURN_SPEED_RIGHT;
    int insideLeft  = INSIDE_TURN_SPEED_LEFT;
    if (!ALLOW_REVERSE) {
      insideRight = max(insideRight, 0);
      insideLeft  = max(insideLeft, 0);
    }
    if (turnDir == +1) {               // turning right: right wheels inside, left wheels outside
      left  = baseL * OUTSIDE_TURN_PERCENT / 100;
      right = insideRight;
    } else if (turnDir == -1) {        // turning left: left wheels inside, right wheels outside
      left  = insideLeft;
      right = baseR * OUTSIDE_TURN_PERCENT / 100;
    }
  } else {
    // PID steering: the correction slows (or reverses) the inside wheels
    runPid();
    if (pidOut > 0) {                  // steer right
      left  = baseL * OUTSIDE_TURN_PERCENT / 100;
      right = baseR - (int)pidOut;
    } else if (pidOut < 0) {           // steer left
      left  = baseL + (int)pidOut;
      right = baseR * OUTSIDE_TURN_PERCENT / 100;
    }
    if (!ALLOW_REVERSE) {
      left  = max(left, 0);
      right = max(right, 0);
    }
  }

  setLeftMotors(left);
  setRightMotors(right);
}

// Speed scaling used while line following
int speedPercent() {
  int p = 100;
  if (phase == P_CLIMB) p = CLIMB_SPEED_PERCENT;
  if (obstacleSlow) p = p * OBSTACLE_SLOW_PERCENT / 100;
  return p;
}

// ---------- Spin in place (360 degrees at the top of the ramp) ----------
void spinMotors() {
  setLeftMotors(SPIN_LEFT_SPEED);      // left forward, right reverse = turn right on the spot
  setRightMotors(-SPIN_RIGHT_SPEED);
}

void startSpin() {
  spinStartYaw = yawDeg;
  spinStartMs  = millis();
  spinMotors();
}

// ---------- Buttons ----------
Button readButton() {
  int val = analogRead(A0);
  if (val < 50)  return RIGHT;
  if (val < 250) return UP;
  if (val < 450) return DOWN;
  if (val < 650) return LEFT;
  if (val < 850) return SELECT;
  return NONE;
}

// ---------- Display helpers ----------
// Elapsed time on the top row (columns 0-5), e.g. " 12.3s"
void showElapsed() {
  char buf[12];
  dtostrf(elapsedMs / 1000.0, 5, 1, buf);
  lcd.setCursor(0, 0);
  lcd.print(buf);
  lcd.print('s');
}

// Distance travelled on the top row (columns 6-13), e.g. " 162.4cm"
void showDistance() {
  char buf[12];
  dtostrf(readDistanceCm(), 6, 1, buf);
  lcd.setCursor(6, 0);
  lcd.print(buf);
  lcd.print("cm");
}

// Line sensor indicators on the top row (columns 14-15): "L-", "-R", "LR" or "--"
void showSensors(bool leftHit, bool rightHit) {
  lcd.setCursor(14, 0);
  lcd.print(leftHit  ? 'L' : '-');
  lcd.print(rightHit ? 'R' : '-');
}

// Bottom row: status text (columns 0-8) and the angle (columns 9-15)
// Live tilt while on the ramp; the measured ramp angle is held once the top has been reached
void showStatusRow() {
  char line[10];
  snprintf(line, sizeof(line), "%-9s", status);
  lcd.setCursor(0, 1);
  lcd.print(line);

  float a = rampDone ? rampAngle : tiltDeg;
  char buf[12];
  dtostrf(a, 6, 1, buf);
  lcd.setCursor(9, 1);
  lcd.print(buf);
  lcd.write((uint8_t)223);             // degree symbol
}

void drawRun(bool leftHit, bool rightHit) {
  showElapsed();
  showDistance();
  if (SHOW_SENSOR_STATUS) showSensors(leftHit, rightHit);
  showStatusRow();
}

// Setting screen
void showSetting() {
  char buf[17];
  lcd.clear();
  lcd.setCursor(0, 0);
  if (btMode) {
    lcd.print("<BLUETOOTH>");
    lcd.setCursor(0, 1);
    lcd.print("L/R=mode SEL=Go");
  } else {
    snprintf(buf, sizeof(buf), "<AUTO> %3dcm", targetCm);
    lcd.print(buf);
    lcd.setCursor(0, 1);
    lcd.print("U/D=10 SEL=Go");
  }
}

// ---------- Run control ----------
void finishRun() {
  stopMotors();
  state = FINISHED;
  setStatus("DONE");
  lastDisplayDraw = 0;                 // redraw right away: final time and distance stay on screen
}

// Called every loop while RUNNING (AUTO mode)
void updateRun(bool leftHit, bool rightHit) {
  unsigned long now = millis();
  elapsedMs += now - lastTickMs;       // run clock keeps counting, even during the stops
  lastTickMs = now;

  bool driving = (phase == P_APPROACH || phase == P_CLIMB ||
                  phase == P_TO_TARGET || phase == P_CONTINUE);
  updateObstacle(OBSTACLE_ENABLED && driving);

  // Task III: stop while something is in the way, carry on when it is gone
  if (driving && obstacleStop) {
    if (!obstacleHold) { obstacleHold = true; stopMotors(); }
    char buf[10];
    snprintf(buf, sizeof(buf), "Obst %2ldcm", lastObstacleCm);
    setStatus(buf);
    return;
  }
  if (obstacleHold) { obstacleHold = false; resetSteering(); }

  switch (phase) {
    case P_APPROACH:                   // line following until the ramp starts
      steer(leftHit, rightHit, speedPercent());
      setStatus("Follow");
      if (tiltDeg > RAMP_ENTER_DEG) {
        if (!rampTimerOn) { rampTimerOn = true; rampSince = now; }
        else if (now - rampSince >= RAMP_ENTER_CONFIRM_MS) {
          phase = P_CLIMB;
          rampAngle = tiltDeg;
          topTimerOn = false;
        }
      } else {
        rampTimerOn = false;
      }
      break;

    case P_CLIMB:                      // on the ramp: show the angle, wait for the top
      steer(leftHit, rightHit, speedPercent());
      setStatus("Climb");
      if (tiltDeg > rampAngle) rampAngle = tiltDeg;    // peak (filtered) angle = ramp angle
      if (tiltDeg < RAMP_TOP_DEG) {
        if (!topTimerOn) { topTimerOn = true; topSince = now; }
        else if (now - topSince >= RAMP_TOP_CONFIRM_MS) {
          stopMotors();
          rampDone = true;
          phase = P_TOP_STOP;
          topStopUntil = now + TOP_STOP_SECONDS * 1000UL;
        }
      } else {
        topTimerOn = false;
      }
      break;

    case P_TOP_STOP: {                 // stop at the top for 4 s
      long msLeft = (long)(topStopUntil - now);
      if (msLeft <= 0) {
        startSpin();
        phase = P_SPIN;
      } else {
        char buf[10];
        snprintf(buf, sizeof(buf), "Top %lds", (msLeft + 999) / 1000);
        setStatus(buf);
      }
      break;
    }

    case P_SPIN: {                     // rotate 360 degrees (measured with the gyro)
      float rot = fabs(yawDeg - spinStartYaw);
      if (rot >= 360.0 - SPIN_MARGIN_DEG || now - spinStartMs >= SPIN_TIMEOUT_MS) {
        stopMotors();
        resetDistance();               // Task I distance is counted from after the ramp
        resetSteering();
        if (SPIN_TEST) { finishRun(); break; }
        phase = P_TO_TARGET;
      } else {
        char buf[10];
        snprintf(buf, sizeof(buf), "Spin %3d", (int)rot);
        setStatus(buf);
      }
      break;
    }

    case P_TO_TARGET:                  // Task I: follow the path for X0 cm
      if (readDistanceCm() >= targetCm - COAST_CM) {
        stopMotors();
        phase = P_TIMED_STOP;
        stopUntil = now + STOP_SECONDS * 1000UL;
      } else {
        steer(leftHit, rightHit, speedPercent());
        setStatus("Follow");
      }
      break;

    case P_TIMED_STOP: {               // stop for 3 s (even group) or 2 s (odd group)
      long msLeft = (long)(stopUntil - now);
      if (msLeft <= 0) {
        phase = P_CONTINUE;
        resetSteering();
      } else {
        char buf[10];
        snprintf(buf, sizeof(buf), "Stop %lds", (msLeft + 999) / 1000);
        setStatus(buf);
      }
      break;
    }

    case P_CONTINUE:                   // carry on following the path
      if (FINISH_ON_CROSS_LINE && leftHit && rightHit) {
        finishRun();
      } else {
        steer(leftHit, rightHit, speedPercent());
        setStatus("Follow");
      }
      break;
  }
}

void startAutoRun() {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Target ");
  lcd.print(targetCm);
  lcd.print(" cm");
  lcd.setCursor(0, 1);
  lcd.print("Starting...");
  delay(1000);                         // 1 second to move your hand away

  resetDistance();                     // distance starts from zero for each run
  elapsedMs = 0;
  rampAngle = 0;
  rampDone = false;
  rampTimerOn = false;
  topTimerOn = false;
  resetObstacle();
  resetSteering();
  phase = (USE_RAMP && mpuOk) ? P_APPROACH : P_TO_TARGET;
  if (SPIN_TEST && mpuOk) { phase = P_SPIN; startSpin(); }   // spin test: go straight to the 360 spin
  state = RUNNING;
  lcd.clear();
  setStatus("Follow");
  lastTickMs = millis();               // clock starts AFTER the delay
  lastDisplayDraw = 0;
}

// ---------- Bluetooth control (Task IV) ----------
int approach(int cur, int target, int step) {
  if (cur < target) return min(cur + step, target);
  if (cur > target) return max(cur - step, target);
  return cur;
}

// Wheel factors (in %) for each command: left wheels, right wheels
void btFactors(char cmd, int &lf, int &rf) {
  switch (cmd) {
    case 'F': lf =  100; rf =  100; break;   // forward
    case 'B': lf = -100; rf = -100; break;   // back
    case 'L': lf = -100; rf =  100; break;   // spin left
    case 'R': lf =  100; rf = -100; break;   // spin right
    case 'G': lf =   25; rf =  100; break;   // forward-left
    case 'H': lf =  100; rf =   25; break;   // forward-right
    case 'I': lf =  -25; rf = -100; break;   // back-left
    case 'J': lf = -100; rf =  -25; break;   // back-right
    default:  lf =    0; rf =    0; break;   // stop
  }
}

// App function buttons (horn, headlight, tail light ...). The car has no spare pins for a horn or lights,
// so these commands are accepted and ignored. Add your own code here if you wire something up.
void btFunction(char c) {
  switch (c) {
    case 'Y': break;                   // horn
    case 'U': case 'u': break;         // headlight on / off
    case 'V': case 'v': break;         // tail light on / off
    case 'W': case 'w': break;         // all lights on / off
    case 'X': case 'x': break;         // hazard lights
    default:  break;                   // anything else is ignored
  }
}

// One single-character command (first app protocol)
void btHandleChar(char c) {
  char u = toupper(c);
  if (u == 'F' || u == 'B' || u == 'L' || u == 'R' || u == 'S' ||
      u == 'G' || u == 'H' || u == 'I' || u == 'J') {
    btCmd = u;
    btJoy = false;
    btLastRx = millis();
  } else if (c >= '1' && c <= '4') {
    static const int levels[4] = {65, 130, 195, 255};   // the app's speed buttons (PWM values)
    btPercent = levels[c - '1'] * 100 / RIGHT_SPEED;    // converted to % of the cruising speed
  } else {
    btFunction(c);
  }
}

// One joystick command such as "F50R30" (second app protocol), s = exactly 6 characters
// Returns false if the text is not a joystick command
bool btHandleJoystick(const char* s) {
  char mv = toupper(s[0]);                              // F or B
  char st = toupper(s[3]);                              // L or R
  if ((mv != 'F' && mv != 'B') || (st != 'L' && st != 'R')) return false;
  for (int i = 1; i <= 2; i++) if (s[i] < '0' || s[i] > '9') return false;
  for (int i = 4; i <= 5; i++) if (s[i] < '0' || s[i] > '9') return false;

  int speed = (s[1] - '0') * 10 + (s[2] - '0');         // 0-99
  int angle = (s[4] - '0') * 10 + (s[5] - '0');         // 0-99
  int base  = map(speed, 0, 99, 0, 255);
  int baseL = base * LEFT_SPEED / RIGHT_SPEED;          // keep the left/right trim so the car drives straight
  int baseR = base;

  // Steering: the inside wheels slow down, stop (half angle) and then reverse (full angle)
  int frac   = min(angle, BT_STEER_FULL_ANGLE) * 100 / BT_STEER_FULL_ANGLE;   // 0-100 %
  int inside = 100 - 2 * frac;                                                // 100 ... 0 ... -100 %
  int fl = baseL, fr = baseR;
  if (st == 'L') fl = baseL * inside / 100;
  else           fr = baseR * inside / 100;
  if (mv == 'B') { fl = -fl; fr = -fr; }

  btJoyL = fl;
  btJoyR = fr;
  btJoy  = true;
  btLastRx = millis();
  return true;
}

// A complete command is in the buffer: joystick string, or one or more single characters
void btProcessBuffer() {
  if (btLen == 6 && btHandleJoystick(btBuf)) {
    btLen = 0;
    return;
  }
  for (byte i = 0; i < btLen; i++) btHandleChar(btBuf[i]);
  btLen = 0;
}

// Collects characters from the HC-05 into commands. A command ends at a newline,
// or when no further character arrives for BT_FRAME_GAP_MS.
void readBluetooth() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    btLastCharMs = millis();
    if (c == '\n' || c == '\r') {
      btProcessBuffer();
      continue;
    }
    if (btLen >= sizeof(btBuf)) btProcessBuffer();      // buffer full: handle what we have
    btBuf[btLen++] = c;
  }
  if (btLen > 0 && millis() - btLastCharMs >= BT_FRAME_GAP_MS) btProcessBuffer();

  if (BT_TIMEOUT_MS > 0 && millis() - btLastRx > BT_TIMEOUT_MS) {
    btCmd = 'S';
    btJoy = false;
  }
}

void startBluetooth() {
  while (Serial.available() > 0) Serial.read();   // throw away old characters
  btCmd = 'S';
  btLen = 0;
  btJoy = false;
  stopMotors();
  resetDistance();
  resetObstacle();
  elapsedMs = 0;
  state = BLUETOOTH;
  lcd.clear();
  lastTickMs = millis();
  lastDisplayDraw = 0;
}

// Called every loop while in BLUETOOTH mode
void updateBluetooth() {
  unsigned long now = millis();
  elapsedMs += now - lastTickMs;
  lastTickMs = now;

  readBluetooth();
  updateObstacle(OBSTACLE_ENABLED);

  int lf, rf;
  btFactors(btCmd, lf, rf);
  bool forwardish = btJoy ? (btJoyL > 0 && btJoyR > 0) : (lf > 0 && rf > 0);

  // Task III in remote mode: never drive forward into an obstacle (back and turn are still allowed)
  if (forwardish && obstacleStop) {
    stopMotors();
    char buf[10];
    snprintf(buf, sizeof(buf), "Obst %2ldcm", lastObstacleCm);
    setStatus(buf);
    return;
  }

  int tl = (LEFT_SPEED  * btPercent / 100) * lf / 100;   // target speeds
  int tr = (RIGHT_SPEED * btPercent / 100) * rf / 100;
  if (btJoy) { tl = btJoyL; tr = btJoyR; }               // joystick command in control

  // Slew limiting: speeds ramp towards the target, so starts, stops and turns are smooth
  if (now - lastSlewMs >= BT_SLEW_INTERVAL_MS) {
    lastSlewMs = now;
    curLeft  = approach(curLeft,  tl, BT_ACCEL_STEP);
    curRight = approach(curRight, tr, BT_ACCEL_STEP);
    setLeftMotors(curLeft);
    setRightMotors(curRight);
  }

  char buf[10];
  if (btJoy) {
    setStatus("BT joy");
  } else {
    snprintf(buf, sizeof(buf), "BT %c %d%%", btCmd, btPercent);
    setStatus(buf);
  }
}

// ---------- State logic ----------
void handleSetting(Button b) {
  switch (b) {
    case UP:                                  // +10 cm
      targetCm += 10;
      if (targetCm > MAX_TARGET_CM) targetCm = MIN_TARGET_CM;
      break;
    case DOWN:                                // -10 cm
      targetCm -= 10;
      if (targetCm < MIN_TARGET_CM) targetCm = MAX_TARGET_CM;
      break;
    case RIGHT:
    case LEFT:                                // switch between AUTO and BLUETOOTH
      btMode = !btMode;
      break;
    case SELECT:
      if (btMode) startBluetooth();
      else        startAutoRun();
      return;
    default:
      break;
  }
  showSetting();
}

void setup() {
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  stopMotors();                  // make sure the car is stationary at power-up

  pinMode(LEFT_SENSOR, INPUT_PULLUP);    // pull-up keeps a clean HIGH level
  pinMode(RIGHT_SENSOR, INPUT_PULLUP);

  // Left encoder on D2: standard external interrupt
  pinMode(LEFT_ENCODER, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(LEFT_ENCODER), leftEncoderISR, RISING);

  // Right encoder on A1: pin-change interrupt
  pinMode(RIGHT_ENCODER, INPUT_PULLUP);
  PCICR  |= (1 << PCIE1);        // enable pin-change interrupts for the A0-A5 group
  PCMSK1 |= (1 << PCINT9);       // ...but only for A1 (A0 is the buttons, A2-A3 are motor pins, A4-A5 are I2C)

  // HC-05 on D0 (receive only)
  Serial.begin(9600);
  UCSR0B &= ~_BV(TXEN0);         // release D1 (the TX pin) so the ultrasonic sensor can use it. Do not use Serial.print()

  lcd.begin(16, 2);
  lcd.print("Keep car still");
  lcd.setCursor(0, 1);
  lcd.print("Calibrating...");
  mpuOk = initMpu();
  if (mpuOk) mpuOk = calibrateMpu();   // gives up quickly if the chip does not answer
  if (!mpuOk) {
    lcd.clear();
    lcd.print("MPU-6050 missing");
    lcd.setCursor(0, 1);
    lcd.print("Ramp disabled");
    delay(1500);
  }
  lastImuUs = micros();

  showSetting();
}

void loop() {
  Button button = readButton();
  bool leftHit  = (digitalRead(LEFT_SENSOR)  == DETECTED);
  bool rightHit = (digitalRead(RIGHT_SENSOR) == DETECTED);

  updateImu();

  // A new press = button down now, nothing down last time, and enough time since the last press
  bool newPress = (button != NONE && lastButton == NONE &&
                   millis() - lastPressMs >= BUTTON_GAP_MS);
  if (newPress) lastPressMs = millis();

  switch (state) {
    case SETTING:
      if (newPress) handleSetting(button);
      break;

    case RUNNING:
      if (newPress && button == SELECT) {
        stopMotors();            // pause = car stops
        pauseStartMs = millis();
        state = PAUSED;
        setStatus("PAUSED");
        lastDisplayDraw = 0;
      } else if (newPress && button == LEFT) {
        stopMotors();            // abort = car stops
        state = SETTING;
        showSetting();
      } else {
        updateRun(leftHit, rightHit);
      }
      break;

    case PAUSED:
      if (newPress && button == SELECT) {
        unsigned long now = millis();
        unsigned long paused = now - pauseStartMs;
        stopUntil    += paused;  // pausing does not use up the stops
        topStopUntil += paused;
        spinStartMs  += paused;
        lastTickMs = now;        // the run clock does not count the paused time
        obstacleHold = false;
        resetSteering();
        if (phase == P_SPIN) spinMotors();     // other phases restart by themselves
        state = RUNNING;
      } else if (newPress && button == LEFT) {
        state = SETTING;         // motors are already stopped
        showSetting();
      }
      break;

    case FINISHED:
      if (newPress && button == SELECT) {
        state = SETTING;
        showSetting();
      }
      break;

    case BLUETOOTH:
      if (newPress && (button == SELECT || button == LEFT)) {
        stopMotors();            // leave Bluetooth mode
        state = SETTING;
        showSetting();
      } else {
        updateBluetooth();
      }
      break;
  }

  if (state != SETTING && millis() - lastDisplayDraw >= 200UL) {   // refresh 5 times a second
    lastDisplayDraw = millis();
    drawRun(leftHit, rightHit);
  }

  lastButton = button;           // no delay(): the loop runs fast so the sensors are checked often
}

// =====================================================================
//  PROJECT WEEK 3 - TASK II ONLY: orientation sensing with ramp navigation and LCD display
//
//  1. Press SELECT. The car follows the line to the ramp.
//  2. On the ramp the LCD shows the ramp angle (measured by the MPU-6050).
//  3. At the top of the ramp it stops for 4 s, then rotates 360 degrees (gyro).
//  4. The run ENDS after the spin: the car stops for good and the LCD keeps the ramp angle and the time.
//
//  Buttons: SELECT = start / pause, LEFT = abort while running,
//           UP on the setting screen = re-zero the tilt sensor (keep the car still and flat)
//           DOWN on the setting screen = turn the IR line sensors ON / OFF
//  Pins: D2 left encoder, A1 right encoder, D11/A3 left motors (IN1/IN2), D3/A2 right motors (IN3/IN4),
//        D12 left line sensor, D13 right line sensor, A0 buttons, D4-D9 LCD, A4 MPU SDA, A5 MPU SCL
// =====================================================================
#include <LiquidCrystal.h>
#include <Wire.h>

// LCD keypad shield: RS, E, D4, D5, D6, D7
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// =====================================================================
//  SHARED SETTINGS (identical in all three task sketches)
// =====================================================================

// ---- L298N motor driver (ENA and ENB jumper caps fitted = channels always enabled) ----
// Each side uses two pins: a PWM pin for speed (first input) and a plain pin for direction (second input).
const int IN1 = 11;               // LEFT motors: speed (PWM)  -> L298N IN1
const int IN2 = A3;               // LEFT motors: direction    -> L298N IN2
const int IN3 = 3;                // RIGHT motors: speed (PWM) -> L298N IN3
const int IN4 = A2;               // RIGHT motors: direction   -> L298N IN4
// If a side runs BACKWARDS when it should go forward, flip its flag (true <-> false)
const bool LEFT_INVERT  = true;
const bool RIGHT_INVERT = true;
const int LEFT_SPEED  = 120;       // left cruising speed (0-255). The left motors run faster, so trim them down
const int RIGHT_SPEED = 140;       // right cruising speed (0-255)

// ---- IR line sensor circuits (digital outputs) ----
const int LEFT_SENSOR  = 12;      // left circuit's digital output
const int RIGHT_SENSOR = 13;      // right circuit's digital output
const int DETECTED     = LOW;     // output level when a line is detected
const bool SHOW_SENSOR_STATUS = true;   // true = show L/R indicators on the LCD, false = hide them

// ---- Turning (same logic as last week) ----
const bool ALLOW_REVERSE = true;           // false = inside wheels stop instead of reversing (for testing)
const int INSIDE_TURN_SPEED_RIGHT = -195;  // right wheels as the inside wheels (car turning right)
const int INSIDE_TURN_SPEED_LEFT  = -180;  // left wheels as the inside wheels (car turning left)
const int OUTSIDE_TURN_PERCENT = 100;      // outside wheels' speed during a turn, as % of normal
const unsigned long TURN_HOLD_MS = 180;    // keep turning this long after the line is no longer seen
// Safety: if the car has been turning for this long without ever driving straight, it has lost the line.
// It stops instead of spinning endlessly. 0 = off.
const unsigned long TURN_TIMEOUT_MS = 3000;

// ---- Wheel encoders (LM393 slot sensors on the back wheels) ----
const int LEFT_ENCODER  = 2;      // D2 = hardware interrupt INT0
const int RIGHT_ENCODER = A1;     // A1 = pin-change interrupt (PCINT9)
const int   SLOTS_PER_DISC    = 20;    // CHECK: number of slits in ONE disc
const float WHEEL_DIAMETER_CM = 6.5;   // CHECK: measure your wheel, then calibrate
const float CM_PER_PULSE = PI * WHEEL_DIAMETER_CM / SLOTS_PER_DISC;
const unsigned long MIN_PULSE_US = 500;  // ignore pulses closer together than this (noise filter)

// ---- Buttons ----
const unsigned long BUTTON_GAP_MS = 60;  // minimum time between accepted presses (debounce)

// =====================================================================
//  TASK II SETTINGS
// =====================================================================

// ---- MPU-6050 (tilt sensor, I2C on A4/A5) ----
const byte  MPU_ADDR = 0x68;               // 0x68 = AD0 not connected, 0x69 = AD0 to 3.3 V
// Chip orientation (axis numbers: 0 = X, 1 = Y, 2 = Z). Use the same values you found with mpu_diagnostic.ino
const int   FWD_AXIS = 1;                  // chip axis that points along the car (front or back)
const int   FWD_SIGN = -1;                  // +1 if that axis points to the FRONT of the car, -1 if it points to the BACK
const int   UP_AXIS  = 2;                  // chip axis that points up/down when the car is flat (reads about +-1 g)
const int   UP_SIGN  = 1;                  // +1 if it reads +1 g when the car is flat, -1 if it reads -1 g
const float YAW_SCALE = 1.0;               // spin correction: real angle / angle the gyro reports
const float TILT_FILTER = 0.1;             // smoothing of the tilt angle (0-1, smaller = smoother)
const float GYRO_SCALE = 65.5;             // LSB per deg/s at the +/-500 deg/s range
const float GYRO_DEADBAND_DPS = 0.3;       // ignore tiny gyro noise when integrating the turn angle
const unsigned long IMU_INTERVAL_MS = 10;
const int   CAL_SAMPLES = 200;             // calibration samples (keep the car still and flat)

// ---- Ramp ----
const float RAMP_ENTER_DEG = 5.0;          // tilt above this (for RAMP_ENTER_CONFIRM_MS) = climbing
const unsigned long RAMP_ENTER_CONFIRM_MS = 100;
const float RAMP_TOP_DEG = 4.0;            // tilt back below this (for RAMP_TOP_CONFIRM_MS) = at the top
const unsigned long RAMP_TOP_CONFIRM_MS = 200;
const int   CLIMB_SPEED_PERCENT = 150;     // extra speed while climbing (the ramp needs more torque)
const unsigned long TOP_STOP_SECONDS = 4;  // stop at the top of the ramp for 4 s, then rotate 360 degrees

// ---- 360-degree spin ----
const int   SPIN_LEFT_SPEED  = 110;        // spin in place (left wheels forward, right wheels reverse)
const int   SPIN_RIGHT_SPEED = 130;
const float SPIN_MARGIN_DEG = 20.0;        // stop this many degrees early to allow for coasting
const unsigned long SPIN_TIMEOUT_MS = 8000;// safety: give up the spin after this long
const bool  SPIN_TEST = false;             // true: SELECT only runs the 360 spin (on flat ground), for tuning

// ---------- Shared state ----------
enum Button { NONE, RIGHT, UP, DOWN, LEFT, SELECT };
enum State  { SETTING, RUNNING, PAUSED, FINISHED };

State  state      = SETTING;
Button lastButton = NONE;
unsigned long lastPressMs = 0;

bool lineSensorsOn = true;         // false = ignore the IR sensors (drive straight)

unsigned long elapsedMs  = 0;      // run clock (counts UP, includes stops, not the paused time)
unsigned long lastTickMs = 0;
unsigned long pauseStartMs = 0;
unsigned long lastDisplayDraw = 0;
char status[17] = "";              // text for the bottom row

// Line following memory
int  turnDir = 0;                  // 0 = straight, +1 = turning right, -1 = turning left
unsigned long turnUntil = 0;
unsigned long lastStraightMs = 0;
bool lineLost = false;

// Encoder pulse counters (changed inside interrupts, so volatile)
// Signed: a wheel being driven in reverse counts backwards
volatile long leftPulses  = 0;
volatile long rightPulses = 0;
volatile unsigned long lastLeftUs  = 0;
volatile unsigned long lastRightUs = 0;
volatile bool leftReversing  = false;
volatile bool rightReversing = false;

enum Phase { P_APPROACH, P_CLIMB, P_TOP_STOP, P_SPIN };
Phase phase = P_APPROACH;

unsigned long topStopUntil = 0;    // end of the stop at the top
unsigned long spinStartMs  = 0;

// MPU-6050 state
bool  mpuOk = false;
float tiltOffset = 0;              // pitch measured at calibration (car flat), subtracted
float gyroBias   = 0;
float tiltDeg = 0;                 // filtered ramp angle, uphill = positive
float yawDeg  = 0;                 // integrated turn angle
unsigned long lastImuUs = 0;

// Ramp state
float rampAngle = 0;
bool  rampDone  = false;
bool  rampTimerOn = false, topTimerOn = false;
unsigned long rampSince = 0, topSince = 0;
float spinStartYaw = 0;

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
      if (rightReversing) rightPulses--; else rightPulses++;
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
}

// ---------- Status text ----------
void setStatus(const char* s) {
  strncpy(status, s, sizeof(status) - 1);
  status[sizeof(status) - 1] = '\0';
}

// ---------- Line following (same logic as last week) ----------
void resetSteering() {
  turnDir = 0;
  lastStraightMs = millis();
  lineLost = false;
}

// Chooses wheel speeds from the two line sensors.
// The line should stay BETWEEN the sensors:
//   left sensor sees the line  -> car has drifted right of the line -> turn LEFT
//   right sensor sees the line -> car has drifted left of the line  -> turn RIGHT
//   line across both sensors   -> stop
// percent = speed scaling (100 = normal)
void steer(bool leftHit, bool rightHit, int percent) {
  unsigned long now = millis();

  if (leftHit && rightHit) {           // line across both sensors: stop
    turnDir = 0;
    lastStraightMs = now;
    stopMotors();
    return;
  }

  if (leftHit)  { turnDir = -1; turnUntil = now + TURN_HOLD_MS; }   // turn LEFT
  if (rightHit) { turnDir = +1; turnUntil = now + TURN_HOLD_MS; }   // turn RIGHT

  // Straighten up only once neither sensor sees the line AND the hold time has passed
  if (turnDir != 0 && !leftHit && !rightHit && now >= turnUntil) turnDir = 0;

  // Lost-line safety: turning for too long without ever going straight
  if (turnDir == 0) {
    lastStraightMs = now;
  } else if (TURN_TIMEOUT_MS > 0 && now - lastStraightMs > TURN_TIMEOUT_MS) {
    lineLost = true;
    stopMotors();
    return;
  }

  int insideRight = INSIDE_TURN_SPEED_RIGHT;
  int insideLeft  = INSIDE_TURN_SPEED_LEFT;
  if (!ALLOW_REVERSE) {                // test mode: no wheel spins backwards
    insideRight = max(insideRight, 0);
    insideLeft  = max(insideLeft, 0);
  }

  int baseL = LEFT_SPEED  * percent / 100;
  int baseR = RIGHT_SPEED * percent / 100;
  int left  = baseL;
  int right = baseR;

  if (turnDir == +1) {                 // turning right: right wheels inside, left wheels outside
    left  = baseL * OUTSIDE_TURN_PERCENT / 100;
    right = insideRight;
  } else if (turnDir == -1) {          // turning left: left wheels inside, right wheels outside
    left  = insideLeft;
    right = baseR * OUTSIDE_TURN_PERCENT / 100;
  }

  setLeftMotors(left);
  setRightMotors(right);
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

// ---------- Run control ----------
// Ends the run: the car stops for good and the final time / distance stay on the screen
void finishRun(const char* msg) {
  stopMotors();
  state = FINISHED;
  setStatus(msg);
  lastDisplayDraw = 0;
}

void setupCommon() {
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  stopMotors();                          // make sure the car is stationary at power-up

  pinMode(LEFT_SENSOR, INPUT_PULLUP);    // pull-up keeps a clean HIGH level
  pinMode(RIGHT_SENSOR, INPUT_PULLUP);

  // Left encoder on D2: standard external interrupt
  pinMode(LEFT_ENCODER, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(LEFT_ENCODER), leftEncoderISR, RISING);

  // Right encoder on A1: pin-change interrupt
  pinMode(RIGHT_ENCODER, INPUT_PULLUP);
  PCICR  |= (1 << PCIE1);        // enable pin-change interrupts for the A0-A5 group
  PCMSK1 |= (1 << PCINT9);       // ...but only for A1
}

// ---------- MPU-6050 ----------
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
  gyroBias   = sumRate / n;
  tiltOffset = sumPitch / n;
  tiltDeg = 0;
  yawDeg  = 0;
  lastImuUs = micros();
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

  float rate = g[UP_AXIS] / GYRO_SCALE - gyroBias;     // turn rate of the car, deg/s
  if (fabs(rate) > GYRO_DEADBAND_DPS) yawDeg += rate * dt * YAW_SCALE;
}

// ---------- Spin in place ----------
void spinMotors() {
  setLeftMotors(SPIN_LEFT_SPEED);      // left forward, right reverse = turn right on the spot
  setRightMotors(-SPIN_RIGHT_SPEED);
}

void startSpin() {
  spinStartYaw = yawDeg;
  spinStartMs  = millis();
  spinMotors();
}

// ---------- Display ----------
void showSetting() {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("T2 Ramp");
  lcd.setCursor(9, 0);
  lcd.print(lineSensorsOn ? "IR:ON" : "IR:OFF");
  lcd.setCursor(0, 1);
  if (mpuOk) lcd.print("UP=zero SEL=Go");
  else       lcd.print("MPU missing!");
}

// Bottom row: status text (columns 0-8) and the angle (columns 9-15)
// Live tilt while on the ramp; the measured ramp angle is held once the top has been reached
void drawRun(bool leftHit, bool rightHit) {
  showElapsed();
  showDistance();
  if (SHOW_SENSOR_STATUS) showSensors(leftHit, rightHit);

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

// ---------- Run ----------
void startRun() {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Task 2: Ramp");
  lcd.setCursor(0, 1);
  lcd.print("Starting...");
  delay(1000);                         // 1 second to move your hand away

  resetDistance();
  elapsedMs = 0;
  rampAngle = 0;
  rampDone = false;
  rampTimerOn = false;
  topTimerOn = false;
  resetSteering();
  phase = P_APPROACH;
  state = RUNNING;
  lcd.clear();
  setStatus("Follow");
  lastTickMs = millis();               // clock starts AFTER the delay
  lastDisplayDraw = 0;
  if (SPIN_TEST) {                     // spin test: go straight to the 360 spin
    phase = P_SPIN;
    startSpin();
  }
}

// Called every loop while RUNNING
void updateRun(bool leftHit, bool rightHit) {
  unsigned long now = millis();
  elapsedMs += now - lastTickMs;
  lastTickMs = now;

  switch (phase) {
    case P_APPROACH:                   // line following until the ramp starts
      steer(leftHit, rightHit, 100);
      if (lineLost) { finishRun("LOST LINE"); break; }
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
      steer(leftHit, rightHit, CLIMB_SPEED_PERCENT);
      if (lineLost) { finishRun("LOST LINE"); break; }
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

    case P_SPIN: {                     // rotate 360 degrees (measured with the gyro), then the task is DONE
      float rot = fabs(yawDeg - spinStartYaw);
      if (rot >= 360.0 - SPIN_MARGIN_DEG || now - spinStartMs >= SPIN_TIMEOUT_MS) {
        rampDone = true;
        finishRun("DONE! ^-^");             // stops the motors for good - no more line following
      } else {
        char buf[10];
        snprintf(buf, sizeof(buf), "Spin %3d", (int)rot);
        setStatus(buf);
      }
      break;
    }
  }
}

void handleSetting(Button b) {
  switch (b) {
    case UP:                                  // re-zero the tilt sensor
      if (mpuOk) {
        lcd.clear();
        lcd.print("Zeroing...");
        lcd.setCursor(0, 1);
        lcd.print("Keep car still");
        calibrateMpu();
      }
      break;
    case DOWN:                                // toggle the IR line sensors
      lineSensorsOn = !lineSensorsOn;
      break;
    case SELECT:
      if (mpuOk) startRun();
      return;
    default:
      break;
  }
  showSetting();
}

void setup() {
  setupCommon();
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
    lcd.print("Check A4 / A5");
    delay(1500);
  }
  lastImuUs = micros();
  showSetting();
}

void loop() {
  Button button = readButton();
  bool leftHit  = lineSensorsOn && (digitalRead(LEFT_SENSOR)  == DETECTED);
  bool rightHit = lineSensorsOn && (digitalRead(RIGHT_SENSOR) == DETECTED);

  updateImu();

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
        topStopUntil += paused;  // pausing does not use up the stop
        spinStartMs  += paused;
        lastTickMs = now;        // the run clock does not count the paused time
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
  }

  if (state != SETTING && millis() - lastDisplayDraw >= 200UL) {   // refresh 5 times a second
    lastDisplayDraw = millis();
    drawRun(leftHit, rightHit);
  }

  lastButton = button;
}
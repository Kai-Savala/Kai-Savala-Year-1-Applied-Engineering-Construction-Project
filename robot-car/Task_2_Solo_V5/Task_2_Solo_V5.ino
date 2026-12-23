// =====================================================================
//  PROJECT WEEK 3 - TASK II (MPU-6050 ONLY): ramp climb with LCD display
//
//  1. Press SELECT. The car drives in a straight line to the ramp.
//  2. On the ramp the LCD shows the ramp angle (measured by the MPU-6050).
//  3. At the top of the ramp it stops for 4 s, then rotates 360 degrees (gyro).
//  4. The run ENDS after the spin: the car stops for good and the LCD keeps the ramp angle and the time.
//
//  Buttons: SELECT = start / pause, LEFT = abort while running,
//           UP on the setting screen = re-zero the tilt sensor (keep the car still and flat)
//  Pins: D11/A3 left motors (IN1/IN2), D3/A2 right motors (IN3/IN4),
//        A0 buttons, D4-D9 LCD, A4 MPU SDA, A5 MPU SCL
// =====================================================================
#include <LiquidCrystal.h>
#include <Wire.h>

// LCD keypad shield: RS, E, D4, D5, D6, D7
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// ---- L298N motor driver (ENA and ENB jumper caps fitted = channels always enabled) ----
// Each side uses two pins: a PWM pin for speed (first input) and a plain pin for direction (second input).
const int IN1 = 11;               // LEFT motors: speed (PWM)  -> L298N IN1
const int IN2 = A3;               // LEFT motors: direction    -> L298N IN2
const int IN3 = 3;                // RIGHT motors: speed (PWM) -> L298N IN3
const int IN4 = A2;               // RIGHT motors: direction   -> L298N IN4
// If a side runs BACKWARDS when it should go forward, flip its flag (true <-> false)
const bool LEFT_INVERT  = true;
const bool RIGHT_INVERT = true;
const int LEFT_SPEED  = 180;       // left cruising speed (0-255). The left motors run faster, so trim them down
const int RIGHT_SPEED = 180;       // right cruising speed (0-255)

// ---- Buttons ----
const unsigned long BUTTON_GAP_MS = 60;  // minimum time between accepted presses (debounce)

// ---- MPU-6050 (tilt sensor, I2C on A4/A5) ----
const byte  MPU_ADDR = 0x68;               // 0x68 = AD0 not connected, 0x69 = AD0 to 3.3 V
// Chip orientation (axis numbers: 0 = X, 1 = Y, 2 = Z). Use the same values you found with mpu_diagnostic.ino
const int   FWD_AXIS = 0;                  // chip axis that points along the car (front or back)
const int   FWD_SIGN = -1;                 // +1 if that axis points to the FRONT of the car, -1 if it points to the BACK
const int   UP_AXIS  = 2;                  // chip axis that points up/down when the car is flat (reads about +-1 g)
const int   UP_SIGN  = 1;                  // +1 if it reads +1 g when the car is flat, -1 if it reads -1 g
const float YAW_SCALE = 1.0;               // spin correction: real angle / angle the gyro reports
const float TILT_FILTER = 0.1;             // smoothing of the tilt angle (0-1, smaller = smoother)
const float GYRO_SCALE = 65.5;             // LSB per deg/s at the +/-500 deg/s range
const float GYRO_DEADBAND_DPS = 0.3;       // ignore tiny gyro noise when integrating the turn angle
const unsigned long IMU_INTERVAL_MS = 10;
const int   CAL_SAMPLES = 200;             // calibration samples (keep the car still and flat)

// ---- Ramp ----
const float RAMP_ENTER_DEG = 6.0;          // tilt above this (for RAMP_ENTER_CONFIRM_MS) = climbing
const unsigned long RAMP_ENTER_CONFIRM_MS = 100;
const float RAMP_TOP_DEG = 4.0;            // tilt back below this (for RAMP_TOP_CONFIRM_MS) = at the top
const unsigned long RAMP_TOP_CONFIRM_MS = 200;
const float RAMP_DROP_DEG = 8.0;           // ALSO counts as "top" when tilt falls this far below the peak angle
const unsigned long CLIMB_MIN_MS = 800;    // ignore top detection for this long after the climb starts
const unsigned long CLIMB_TIMEOUT_MS = 0; // safety: treat the car as at the top after this long climbing (0 = off)
const int   CLIMB_SPEED_PERCENT = 115;     // extra speed while climbing (the ramp needs more torque)
const unsigned long TOP_STOP_SECONDS = 4;  // stop at the top of the ramp for 4 s, then rotate 360 degrees

// ---- 360-degree spin ----
const int   SPIN_LEFT_SPEED  = 110;        // spin in place (left wheels forward, right wheels reverse)
const int   SPIN_RIGHT_SPEED = 130;
const float SPIN_MARGIN_DEG = 20.0;        // stop this many degrees early to allow for coasting
const unsigned long SPIN_TIMEOUT_MS = 8000;// safety: give up the spin after this long
const bool  SPIN_TEST = false;             // true: SELECT only runs the 360 spin (on flat ground), for tuning

// ---------- State ----------
enum Button { NONE, RIGHT, UP, DOWN, LEFT, SELECT };
enum State  { SETTING, RUNNING, PAUSED, FINISHED };
enum Phase  { P_APPROACH, P_CLIMB, P_TOP_STOP, P_SPIN };

State  state      = SETTING;
Phase  phase      = P_APPROACH;
Button lastButton = NONE;
unsigned long lastPressMs = 0;

unsigned long elapsedMs  = 0;      // run clock (counts UP, includes stops, not the paused time)
unsigned long lastTickMs = 0;
unsigned long pauseStartMs = 0;
unsigned long lastDisplayDraw = 0;
char status[17] = "";              // text for the bottom row

unsigned long topStopUntil = 0;    // end of the stop at the top
unsigned long spinStartMs  = 0;

// MPU-6050 state
bool  mpuOk = false;
float tiltOffset = 0;              // pitch measured at calibration (car flat), subtracted
float gyroBias   = 0;
float tiltDeg = 0;                 // filtered ramp angle, uphill = positive
float yawDeg  = 0;                 // integrated turn angle
unsigned long lastImuUs = 0;
int   mpuFails  = 0;               // consecutive failed reads
int   mpuSame   = 0;               // consecutive reads with identical raw data (= frozen chip)
int   mpuResets = 0;               // how many times the chip had to be re-initialised
int16_t prevA[3] = {0, 0, 0}, prevG[3] = {0, 0, 0};

// Ramp state
float rampAngle = 0;
bool  rampDone  = false;
bool  rampTimerOn = false, topTimerOn = false;
unsigned long rampSince = 0, topSince = 0;
unsigned long climbStartMs = 0;
float spinStartYaw = 0;

// ---------- Motor control ----------
// Speed from -255 (full reverse) to +255 (full forward)
// Forward : direction pin LOW,  PWM = speed
// Reverse : direction pin HIGH, PWM inverted (255 - |speed|); the HIGH/HIGH part of each cycle just brakes
// Stopped : both inputs LOW (brake)
void setLeftMotors(int speed) {
  speed = constrain(speed, -255, 255);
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
}

// Drive straight; the different left/right speeds compensate for drift. percent = speed scaling (100 = normal)
void driveStraight(int percent) {
  setLeftMotors(LEFT_SPEED  * percent / 100);
  setRightMotors(RIGHT_SPEED * percent / 100);
}

// ---------- Status text ----------
void setStatus(const char* s) {
  strncpy(status, s, sizeof(status) - 1);
  status[sizeof(status) - 1] = '\0';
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

// If the chip froze or fell asleep (e.g. a motor current spike dipped its supply and reset it),
// send the same start-up settings again. The calibration offsets are kept.
void recoverMpu() {
  initMpu();                           // wake up + same filter and gyro range as at start-up
  delay(30);                           // let the chip settle
  mpuFails = 0;
  mpuSame  = 0;
  mpuResets++;
  lastImuUs = micros();
}

// Called every loop; reads the chip every IMU_INTERVAL_MS
void updateImu() {
  if (!mpuOk) return;
  unsigned long nowUs = micros();
  if (nowUs - lastImuUs < IMU_INTERVAL_MS * 1000UL) return;
  float dt = (nowUs - lastImuUs) / 1000000.0;
  lastImuUs = nowUs;

  int16_t a[3], g[3];
  if (!readMpu(a, g)) {
    if (++mpuFails >= 3) recoverMpu();           // bus keeps failing: restart the chip
    return;
  }
  mpuFails = 0;

  // A working chip always has a little noise, so identical raw data many times in a row = frozen
  bool same = true;
  for (int i = 0; i < 3; i++) {
    if (a[i] != prevA[i] || g[i] != prevG[i]) same = false;
    prevA[i] = a[i];
    prevG[i] = g[i];
  }
  if (same) {
    if (++mpuSame >= 5) { recoverMpu(); return; }   // about 50 ms of identical data
  } else {
    mpuSame = 0;
  }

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
  lcd.setCursor(0, 1);
  if (mpuOk) lcd.print("UP=zero SEL=Go");
  else       lcd.print("MPU missing!");
}

// Top row: elapsed time. Bottom row: status text (columns 0-8) and the angle (columns 9-15)
// Live tilt while on the ramp; the measured ramp angle is held once the top has been reached
void drawRun() {
  char buf[12];
  dtostrf(elapsedMs / 1000.0, 5, 1, buf);
  lcd.setCursor(0, 0);
  lcd.print(buf);
  lcd.print('s');
  if (mpuResets > 0) {                 // R1, R2, ... = how many times the chip had to be restarted
    lcd.setCursor(13, 0);
    lcd.print('R');
    lcd.print(min(mpuResets, 99));
  }

  char line[10];
  snprintf(line, sizeof(line), "%-9s", status);
  lcd.setCursor(0, 1);
  lcd.print(line);

  float a = rampDone ? rampAngle : tiltDeg;
  dtostrf(a, 6, 1, buf);
  lcd.setCursor(9, 1);
  lcd.print(buf);
  lcd.write((uint8_t)223);             // degree symbol
}

// ---------- Run control ----------
// Ends the run: the car stops for good and the final time / ramp angle stay on the screen
void finishRun(const char* msg) {
  stopMotors();
  state = FINISHED;
  setStatus(msg);
  lastDisplayDraw = 0;
}

void startRun() {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Task 2: Ramp");
  lcd.setCursor(0, 1);
  lcd.print("Starting...");
  delay(1000);                         // 1 second to move your hand away

  elapsedMs = 0;
  rampAngle = 0;
  rampDone = false;
  rampTimerOn = false;
  topTimerOn = false;
  phase = P_APPROACH;
  state = RUNNING;
  lcd.clear();
  setStatus("Drive");
  lastTickMs = millis();               // clock starts AFTER the delay
  lastDisplayDraw = 0;
  if (SPIN_TEST) {                     // spin test: go straight to the 360 spin
    phase = P_SPIN;
    startSpin();
  }
}

// Called every loop while RUNNING
void updateRun() {
  unsigned long now = millis();
  elapsedMs += now - lastTickMs;
  lastTickMs = now;

  switch (phase) {
    case P_APPROACH:                   // straight driving until the ramp starts
      driveStraight(100);
      setStatus("Drive");
      if (tiltDeg > RAMP_ENTER_DEG) {
        if (!rampTimerOn) { rampTimerOn = true; rampSince = now; }
        else if (now - rampSince >= RAMP_ENTER_CONFIRM_MS) {
          phase = P_CLIMB;
          rampAngle = tiltDeg;
          climbStartMs = now;
          topTimerOn = false;
        }
      } else {
        rampTimerOn = false;
      }
      break;

    case P_CLIMB:                      // on the ramp: show the angle, wait for the top
      driveStraight(CLIMB_SPEED_PERCENT);
      setStatus("Climb");
      if (tiltDeg > rampAngle) rampAngle = tiltDeg;    // peak (filtered) angle = ramp angle
      {
        bool timedOut = (CLIMB_TIMEOUT_MS > 0 && now - climbStartMs >= CLIMB_TIMEOUT_MS);
        // "Top" = tilt below the fixed threshold OR clearly below the peak angle seen on the ramp
        float topLimit = max(RAMP_TOP_DEG, rampAngle - RAMP_DROP_DEG);
        bool belowTop = (now - climbStartMs >= CLIMB_MIN_MS) && (tiltDeg < topLimit);
        if (belowTop) {
          if (!topTimerOn) { topTimerOn = true; topSince = now; }
        } else {
          topTimerOn = false;
        }
        if ((topTimerOn && now - topSince >= RAMP_TOP_CONFIRM_MS) || timedOut) {
          stopMotors();
          rampDone = true;
          phase = P_TOP_STOP;
          topStopUntil = now + TOP_STOP_SECONDS * 1000UL;
        }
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
        finishRun("DONE! ^-^");        // stops the motors for good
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
    case SELECT:
      if (mpuOk) startRun();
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
  stopMotors();                        // make sure the car is stationary at power-up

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
        updateRun();
      }
      break;

    case PAUSED:
      if (newPress && button == SELECT) {
        unsigned long now = millis();
        unsigned long paused = now - pauseStartMs;
        topStopUntil += paused;  // pausing does not use up the stop
        spinStartMs  += paused;
        climbStartMs += paused;
        lastTickMs = now;        // the run clock does not count the paused time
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
    drawRun();
  }

  lastButton = button;
}

// =====================================================================
//  PROJECT WEEK 3 - TASK III ONLY: obstacle detection with autonomous response
//
//  The car follows the line (same logic as last week) and STOPS when the ultrasonic sensor
//  sees an obstacle closer than OBSTACLE_STOP_CM. It carries on when the obstacle is removed.
//  A line across both sensors ends the run.
//
//  Buttons: SELECT = start / pause, LEFT = abort while running
//  Pins: D2 left encoder, A1 right encoder, D11/A3 left motors (IN1/IN2), D3/A2 right motors (IN3/IN4),
//        D12 left line sensor, D13 right line sensor, A0 buttons, D4-D9 LCD,
//        D1 ultrasonic sensor (Trig to the pin, Echo to the same pin through 1 kOhm)
//  Serial is NOT started in this sketch, so D1 is a normal pin.
// =====================================================================
#include <LiquidCrystal.h>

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
const int LEFT_SPEED  = 95;       // left cruising speed (0-255). The left motors run faster, so trim them down
const int RIGHT_SPEED = 110;       // right cruising speed (0-255)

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
//  TASK III SETTINGS
// =====================================================================
const int  SONAR_PIN = 1;                       // D1: Trig and Echo on one pin
const unsigned long SONAR_TIMEOUT_US = 6000UL;  // about 1 m; also limits how long each ping blocks the loop
const unsigned long SONAR_INTERVAL_MS = 60;     // time between pings
const int  OBSTACLE_STOP_CM = 10;               // closer than this: stop
const int  OBSTACLE_CLEAR_MARGIN_CM = 5;        // must be this much beyond the stop distance before moving again
const bool RESUME_WHEN_CLEAR = true;            // true = carry on when the obstacle is removed, false = end the run
const bool FINISH_ON_CROSS_LINE = true;         // a line across both sensors ends the run

// ---------- Shared state ----------
enum Button { NONE, RIGHT, UP, DOWN, LEFT, SELECT };
enum State  { SETTING, RUNNING, PAUSED, FINISHED };

State  state      = SETTING;
Button lastButton = NONE;
unsigned long lastPressMs = 0;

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

bool obstacleStop = false, obstacleHold = false;
byte stopHits = 0;
long lastObstacleCm = 999;
unsigned long lastPingMs = 0;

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

void updateObstacle() {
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
}

// ---------- Display ----------
void showSetting() {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Task 3: Obstacle");
  lcd.setCursor(0, 1);
  lcd.print("SEL=Go");
}

// Bottom row: status text (columns 0-8) and the distance the ultrasonic sensor sees (columns 9-15)
void drawRun(bool leftHit, bool rightHit) {
  showElapsed();
  showDistance();
  if (SHOW_SENSOR_STATUS) showSensors(leftHit, rightHit);

  char line[10];
  snprintf(line, sizeof(line), "%-9s", status);
  lcd.setCursor(0, 1);
  lcd.print(line);

  char buf[10];
  if (lastObstacleCm >= 999) snprintf(buf, sizeof(buf), "  ---cm");
  else                       snprintf(buf, sizeof(buf), "%5ldcm", lastObstacleCm);
  lcd.setCursor(9, 1);
  lcd.print(buf);
}

// ---------- Run ----------
void startRun() {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Task 3: Obstacle");
  lcd.setCursor(0, 1);
  lcd.print("Starting...");
  delay(1000);                         // 1 second to move your hand away

  resetDistance();
  elapsedMs = 0;
  obstacleStop = false;
  obstacleHold = false;
  stopHits = 0;
  lastObstacleCm = 999;
  resetSteering();
  state = RUNNING;
  lcd.clear();
  setStatus("Follow");
  lastTickMs = millis();               // clock starts AFTER the delay
  lastDisplayDraw = 0;
}

// Called every loop while RUNNING
void updateRun(bool leftHit, bool rightHit) {
  unsigned long now = millis();
  elapsedMs += now - lastTickMs;
  lastTickMs = now;

  updateObstacle();

  // Task III: stop while something is in the way
  if (obstacleStop) {
    if (!RESUME_WHEN_CLEAR) { finishRun("OBSTACLE"); return; }
    if (!obstacleHold) { obstacleHold = true; stopMotors(); }
    setStatus("OBSTACLE");
    return;
  }
  if (obstacleHold) {                  // the way is clear again: carry on
    obstacleHold = false;
    resetSteering();
  }

  if (FINISH_ON_CROSS_LINE && leftHit && rightHit) {
    finishRun("DONE");
    return;
  }

  steer(leftHit, rightHit, 100);
  if (lineLost) finishRun("LOST LINE");
  else          setStatus("Follow");
}

void handleSetting(Button b) {
  if (b == SELECT) {
    startRun();
    return;
  }
  showSetting();
}

void setup() {
  setupCommon();
  lcd.begin(16, 2);
  showSetting();
}

void loop() {
  Button button = readButton();
  bool leftHit  = (digitalRead(LEFT_SENSOR)  == DETECTED);
  bool rightHit = (digitalRead(RIGHT_SENSOR) == DETECTED);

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
        lastTickMs = millis();   // the run clock does not count the paused time
        obstacleHold = false;
        resetSteering();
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
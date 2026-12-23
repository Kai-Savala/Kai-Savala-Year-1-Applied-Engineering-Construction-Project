#include <LiquidCrystal.h>

// LCD keypad shield: RS, E, D4, D5, D6, D7
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// ---- L298N motor driver pins ----
// "Left" and "right" match the REAL sides of the car (confirmed with the side test):
// the D11 / A4 / A5 group drives the LEFT wheels, the D3 / A2 / A3 group drives the RIGHT wheels.
const int ENA = 11;  // PWM: speed, LEFT motors
const int IN1 = A4;  // direction, LEFT motors
const int IN2 = A5;
const int ENB = 3;   // PWM: speed, RIGHT motors
const int IN3 = A2;  // direction, RIGHT motors
const int IN4 = A3;
const int LEFT_SPEED = 78;   // left cruising speed (0-255). The left motors run faster, so trim them down
const int RIGHT_SPEED = 93;  // right cruising speed (0-255)

// ---- IR line sensor circuits (digital outputs) ----
const int LEFT_SENSOR = 12;            // left circuit's digital output
const int RIGHT_SENSOR = 13;           // right circuit's digital output
const int DETECTED = LOW;              // output level when a line is detected
const bool SHOW_SENSOR_STATUS = true;  // true = show L/R indicators on the LCD, false = hide them

// ---- Turning tuning (adjust these while testing) ----
// TEST SWITCH: true  = inside wheels may reverse (negative speeds below are used)
//              false = any negative inside speed is replaced by 0 (wheel stops instead of reversing)
// Use false to check the turning DIRECTION on its own.
const bool ALLOW_REVERSE = true;

// Inside wheels during a turn: negative = reverse (sharpest), 0 = stopped, positive = slow forward
const int INSIDE_TURN_SPEED_RIGHT = -195;  // right wheels as the inside wheels (car turning right)
const int INSIDE_TURN_SPEED_LEFT = -180;   // left wheels as the inside wheels (car turning left)
const int OUTSIDE_TURN_PERCENT = 100;      // outside wheels' speed during a turn, as % of normal
                                           // (above 100 speeds them up, which tightens the turn;
                                           // try about 130 to help left turns while the left can't reverse)
const unsigned long TURN_HOLD_MS = 180;    // keep turning this long after the line is no longer seen

// ---- Wheel encoders (LM393 slot sensors on the back wheels) ----
const int LEFT_ENCODER = 2;           // D2 = hardware interrupt INT0
const int RIGHT_ENCODER = 0;          // A1 = pin-change interrupt (PCINT9)
const int SLOTS_PER_DISC = 20;        // CHECK: number of slits in ONE disc
const float WHEEL_DIAMETER_CM = 6.5;  // CHECK: measure your wheel, then calibrate
const float CM_PER_PULSE = PI * WHEEL_DIAMETER_CM / SLOTS_PER_DISC;
const unsigned long MIN_PULSE_US = 500;  // ignore pulses closer together than this (noise filter)

// ---- Buttons ----
const unsigned long BUTTON_GAP_MS = 60;  // minimum time between accepted presses (debounce)

// Declaration of buttons and states
enum Button { NONE,
              RIGHT,
              UP,
              DOWN,
              LEFT,
              SELECT };
enum State { SETTING,
             RUNNING,
             PAUSED,
             FINISHED };

State state = SETTING;
Button lastButton = NONE;
unsigned long lastPressMs = 0;

// Timer setting: minutes, seconds
int values[2] = { 1, 0 };  // default 01:00
const int maxVals[2] = { 90, 59 };
int selected = 0;  // 0 = minutes, 1 = seconds

// Countdown
unsigned long remaining = 0;  // seconds left
unsigned long lastTick = 0;   // millis() of the last 1-second tick

// "Time's up" blinking
unsigned long lastBlink = 0;
bool blinkOn = false;

// Display refresh for distance / sensor indicators
unsigned long lastDisplayDraw = 0;

// Turn memory (keeps a turn going briefly after the line is no longer seen)
int turnDir = 0;  // 0 = straight, +1 = turning right, -1 = turning left
unsigned long turnUntil = 0;

// Encoder pulse counters (changed inside interrupts, so volatile)
// Signed: a wheel being driven in reverse counts backwards
volatile long leftPulses = 0;
volatile long rightPulses = 0;
volatile unsigned long lastLeftUs = 0;
volatile unsigned long lastRightUs = 0;
volatile bool leftReversing = false;
volatile bool rightReversing = false;

// ---------- Encoder interrupts ----------
// Left encoder: runs on every rising edge at D2 (one per slot)
void leftEncoderISR() {
  unsigned long now = micros();
  if (now - lastLeftUs >= MIN_PULSE_US) {
    if (leftReversing) leftPulses--;
    else leftPulses++;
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
      rightPulses++;
      lastRightUs = now;
    }
  }
  lastLevel = level;
}

void resetDistance() {
  noInterrupts();
  leftPulses = 0;
  rightPulses = 0;
  interrupts();
}

// Distance travelled by the centre of the car, in metres (average of both wheels)
float readDistanceM() {
  noInterrupts();  // copy both counters without an interrupt changing them
  long l = leftPulses;
  long r = rightPulses;
  interrupts();
  float avgPulses = (l + r) / 2.0;
  return avgPulses * CM_PER_PULSE / 100.0;
}

// ---------- Motor control ----------
// Speed from -255 (full reverse) to +255 (full forward)
void setLeftMotors(int speed) {
  speed = constrain(speed, -255, 255);
  leftReversing = (speed < 0);
  digitalWrite(IN1, speed >= 0 ? HIGH : LOW);
  digitalWrite(IN2, speed >= 0 ? LOW : HIGH);
  analogWrite(ENA, abs(speed));
}

void setRightMotors(int speed) {
  speed = constrain(speed, -255, 255);
  rightReversing = (speed < 0);
  digitalWrite(IN3, speed >= 0 ? HIGH : LOW);
  digitalWrite(IN4, speed >= 0 ? LOW : HIGH);
  analogWrite(ENB, abs(speed));
}

void driveForward() {
  turnDir = 0;  // forget any old turn
  setLeftMotors(LEFT_SPEED);
  setRightMotors(RIGHT_SPEED);
}

void stopMotors() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  leftReversing = false;
  rightReversing = false;
}

// Chooses wheel speeds from the two line sensors.
// The line should stay BETWEEN the sensors:
//   left sensor sees the line  -> car has drifted right of the line -> turn LEFT
//   right sensor sees the line -> car has drifted left of the line  -> turn RIGHT
void steer(bool leftHit, bool rightHit) {
  unsigned long now = millis();

  if (leftHit && rightHit) {  // line across both sensors: stop
    turnDir = 0;
    stopMotors();
    return;
  }

  if (leftHit) {
    turnDir = -1;
    turnUntil = now + TURN_HOLD_MS;
  }  // turn LEFT
  if (rightHit) {
    turnDir = +1;
    turnUntil = now + TURN_HOLD_MS;
  }  // turn RIGHT

  // Straighten up only once neither sensor sees the line AND the hold time has passed
  if (turnDir != 0 && !leftHit && !rightHit && now >= turnUntil) turnDir = 0;

  int insideRight = INSIDE_TURN_SPEED_RIGHT;
  int insideLeft = INSIDE_TURN_SPEED_LEFT;
  if (!ALLOW_REVERSE) {  // test mode: no wheel spins backwards
    insideRight = max(insideRight, 0);
    insideLeft = max(insideLeft, 0);
  }

  int left = LEFT_SPEED;
  int right = RIGHT_SPEED;

  if (turnDir == +1) {  // turning right: right wheels inside, left wheels outside
    left = LEFT_SPEED * OUTSIDE_TURN_PERCENT / 100;
    right = insideRight;
  } else if (turnDir == -1) {  // turning left: left wheels inside, right wheels outside
    left = insideLeft;
    right = RIGHT_SPEED * OUTSIDE_TURN_PERCENT / 100;
  }

  setLeftMotors(left);
  setRightMotors(right);
}

// ---------- Buttons ----------
Button readButton() {
  int val = analogRead(A0);
  if (val < 50) return RIGHT;
  if (val < 250) return UP;
  if (val < 450) return DOWN;
  if (val < 650) return LEFT;
  if (val < 850) return SELECT;
  return NONE;
}

// ---------- Display helpers ----------
unsigned long valuesToSeconds() {
  return (unsigned long)values[0] * 60UL
         + (unsigned long)values[1];
}

void printTwoDigits(unsigned long n) {
  if (n < 10) lcd.print('0');
  lcd.print(n);
}

// Draws MM:SS on the top row (columns 0-4)
void showTime(unsigned long total) {
  lcd.setCursor(0, 0);
  printTwoDigits(total / 60UL);
  lcd.print(':');
  printTwoDigits(total % 60UL);
}

// Clears the bottom row, then prints a message on it
void showMessage(const char* msg) {
  lcd.setCursor(0, 1);
  lcd.print("                ");
  lcd.setCursor(0, 1);
  lcd.print(msg);
}

// Distance travelled on the top row (columns 6-12), e.g. "162.45m"
void showDistance() {
  char buf[12];
  dtostrf(readDistanceM(), 6, 2, buf);  // right-aligned, 2 decimals, so old digits are overwritten
  lcd.setCursor(6, 0);
  lcd.print(buf);
  lcd.print('m');
}

// Line sensor indicators on the top row (columns 14-15): "L-", "-R", "LR" or "--"
void showSensors(bool leftHit, bool rightHit) {
  lcd.setCursor(14, 0);
  lcd.print(leftHit ? 'L' : '-');
  lcd.print(rightHit ? 'R' : '-');
}

// Setting screen: time on top, ^^ marker under the selected field
void showSetting() {
  showTime(valuesToSeconds());
  lcd.setCursor(0, 1);
  lcd.print("                ");
  lcd.setCursor(selected * 3, 1);
  lcd.print("^^");
  lcd.setCursor(9, 1);
  lcd.print("SEL=Go");
}

// ---------- State logic ----------
void handleSetting(Button b) {
  switch (b) {
    case UP:
      values[selected]++;
      if (values[selected] > maxVals[selected]) values[selected] = 0;
      break;
    case DOWN:
      values[selected]--;
      if (values[selected] < 0) values[selected] = maxVals[selected];
      break;
    case RIGHT:
    case LEFT:
      selected = (selected + 1) % 2;  // only two fields, so both toggle
      break;
    case SELECT:
      remaining = valuesToSeconds();
      if (remaining > 0) {
        showTime(remaining);
        showMessage("Starting...");
        delay(1000);  // 1 second to move your hand away

        resetDistance();  // distance starts from zero for each run
        state = RUNNING;
        lastTick = millis();  // timer starts AFTER the delay
        driveForward();       // car starts moving
        showMessage("SEL=Pause L=Stop");
        return;
      }
      break;
    default:
      break;
  }
  showSetting();
}

void updateCountdown() {
  if (millis() - lastTick >= 1000UL) {
    lastTick += 1000UL;  // += keeps the timing from drifting
    remaining--;
    showTime(remaining);

    if (remaining == 0) {
      stopMotors();  // car stops the moment the timer ends
      state = FINISHED;
      blinkOn = true;
      lastBlink = millis();
      showMessage("** TIME'S UP **");
    }
  }
}

void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  stopMotors();  // make sure the car is stationary at power-up

  pinMode(LEFT_SENSOR, INPUT_PULLUP);  // pull-up keeps a clean HIGH level
  pinMode(RIGHT_SENSOR, INPUT_PULLUP);

  // Left encoder on D2: standard external interrupt
  pinMode(LEFT_ENCODER, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(LEFT_ENCODER), leftEncoderISR, RISING);

  // Right encoder on A1: pin-change interrupt
  pinMode(RIGHT_ENCODER, INPUT_PULLUP);
  PCICR |= (1 << PCIE1);    // enable pin-change interrupts for the A0-A5 group
  PCMSK1 |= (1 << PCINT9);  // ...but only for A1 (A0 is the buttons, A2-A5 are motor pins)

  lcd.begin(16, 2);
  showSetting();
  showDistance();
}

void loop() {
  Button button = readButton();
  bool leftHit = (digitalRead(LEFT_SENSOR) == DETECTED);
  bool rightHit = (digitalRead(RIGHT_SENSOR) == DETECTED);

  // A new press = button down now, nothing down last time, and enough time since the last press
  bool newPress = (button != NONE && lastButton == NONE && millis() - lastPressMs >= BUTTON_GAP_MS);
  if (newPress) lastPressMs = millis();

  switch (state) {
    case SETTING:
      if (newPress) handleSetting(button);
      break;

    case RUNNING:
      if (newPress && button == SELECT) {
        stopMotors();  // pause = car stops
        state = PAUSED;
        showMessage("SEL=Go  L=Stop");
      } else if (newPress && button == LEFT) {
        stopMotors();  // abort = car stops
        state = SETTING;
        showSetting();
      } else {
        updateCountdown();
        if (state == RUNNING) steer(leftHit, rightHit);  // skipped if the timer just ended
      }
      break;

    case PAUSED:
      if (newPress && button == SELECT) {
        state = RUNNING;
        lastTick = millis();  // resume with a fresh 1-second interval
        driveForward();       // car moves again
        showMessage("SEL=Pause L=Stop");
      } else if (newPress && button == LEFT) {
        state = SETTING;  // motors are already stopped
        showSetting();
      }
      break;

    case FINISHED:
      if (millis() - lastBlink >= 500UL) {
        lastBlink = millis();
        blinkOn = !blinkOn;
        showMessage(blinkOn ? "** TIME'S UP **" : "");
      }
      if (newPress && button == SELECT) {
        state = SETTING;
        showSetting();
      }
      break;
  }

  if (millis() - lastDisplayDraw >= 200UL) {  // refresh 5 times a second
    lastDisplayDraw = millis();
    showDistance();
    if (SHOW_SENSOR_STATUS) showSensors(leftHit, rightHit);
  }

  lastButton = button;  // no delay(): the loop runs fast so the sensors are checked often
}

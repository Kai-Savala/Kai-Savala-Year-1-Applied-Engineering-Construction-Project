#include <LiquidCrystal.h>

// LCD keypad shield: RS, E, D4, D5, D6, D7
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// ---- L298N motor driver pins (change to match YOUR wiring) ----
const int ENB = 11;               // PWM: speed, right motors
const int IN3 = A4;               // direction, right motors
const int IN4 = A5;
const int ENA = 3;                // PWM: speed, left motors
const int IN1 = A2;               // direction, left motors
const int IN2 = A3;
const int MOTOR_SPEED = 90;      // left side speed (0-255)
const int MOTOR_SPEED_SLOW = 90; // right side speed, slower to correct drift

// ---- IR obstacle sensor circuits (digital outputs) ----
const int LEFT_SENSOR  = 12;      // left circuit's digital output
const int RIGHT_SENSOR = 13;      // right circuit's digital output
const int DETECTED     = LOW;    // output level when an object is detected (use LOW if inverted)
const int TURN_SPEED   = 0;       // speed of the inside wheels while turning away
const bool SHOW_SENSOR_STATUS = true;   // true = show L/R indicators on the LCD, false = hide them

// ---- Wheel encoders (LM393 slot sensors on the back wheels) ----
const int LEFT_ENCODER  = 1;      // D2 = hardware interrupt INT0
const int RIGHT_ENCODER = A1;     // A1 = pin-change interrupt (PCINT9)
const int   SLOTS_PER_DISC   = 20;     // CHECK: number of slits in ONE disc
const float WHEEL_DIAMETER_CM = 2.5;   // CHECK: measure your wheel, then calibrate (see notes)
const float CM_PER_PULSE = PI * WHEEL_DIAMETER_CM / SLOTS_PER_DISC;
const unsigned long MIN_PULSE_US = 500;  // ignore pulses closer together than this (noise filter)

// Declaration of buttons and states
enum Button { NONE, RIGHT, UP, DOWN, LEFT, SELECT };
enum State  { SETTING, RUNNING, PAUSED, FINISHED };

State  state      = SETTING;
Button lastButton = NONE;

// Timer setting: minutes, seconds
int values[2]        = {0, 10};    // default 00:10
const int maxVals[2] = {90, 59};
int selected = 0;                  // 0 = minutes, 1 = seconds

// Countdown
unsigned long remaining = 0;       // seconds left
unsigned long lastTick  = 0;       // millis() of the last 1-second tick

// "Time's up" blinking
unsigned long lastBlink = 0;
bool blinkOn = false;

// Display refresh for distance / sensor indicators
unsigned long lastDisplayDraw = 0;

// Encoder pulse counters (changed inside interrupts, so volatile)
volatile unsigned long leftPulses  = 0;
volatile unsigned long rightPulses = 0;
volatile unsigned long lastLeftUs  = 0;
volatile unsigned long lastRightUs = 0;

// ---------- Encoder interrupts ----------
// Left encoder: runs on every rising edge at D2 (one per slot)
void leftEncoderISR() {
  unsigned long now = micros();
  if (now - lastLeftUs >= MIN_PULSE_US) {
    leftPulses++;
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
  leftPulses  = 0;
  rightPulses = 0;
  interrupts();
}

// Distance travelled by the centre of the car, in metres (average of both wheels)
float readDistanceM() {
  noInterrupts();                      // copy both counters without an interrupt changing them
  unsigned long l = leftPulses;
  unsigned long r = rightPulses;
  interrupts();
  float avgPulses = (l + r) / 2.0;
  return avgPulses * CM_PER_PULSE / 100.0;
}

// ---------- Motor control ----------
void driveForward() {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  analogWrite(ENA, MOTOR_SPEED);
  analogWrite(ENB, MOTOR_SPEED_SLOW);
}

void stopMotors() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

// Chooses left/right wheel speeds from the two obstacle sensors
void steer(bool leftHit, bool rightHit) {
  int left  = MOTOR_SPEED;
  int right = MOTOR_SPEED_SLOW;

  if (leftHit && rightHit) {         // blocked on both sides: stop
    left  = 0;
    right = 0;
  } else if (leftHit) {              // object on the left: slow the right wheels, veer right
    right = TURN_SPEED;
  } else if (rightHit) {             // object on the right: slow the left wheels, veer left
    left = TURN_SPEED;
  }

  analogWrite(ENA, left);
  analogWrite(ENB, right);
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
  dtostrf(readDistanceM(), 6, 2, buf);   // right-aligned, 2 decimals, so old digits are overwritten
  lcd.setCursor(6, 0);
  lcd.print(buf);
  lcd.print('m');
}

// Obstacle sensor indicators on the top row (columns 14-15): "L-", "-R", "LR" or "--"
void showSensors(bool leftHit, bool rightHit) {
  lcd.setCursor(14, 0);
  lcd.print(leftHit  ? 'L' : '-');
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
      selected = (selected + 1) % 2;     // only two fields, so both toggle
      break;
    case SELECT:
      remaining = valuesToSeconds();
      if (remaining > 0) {
        showTime(remaining);
        showMessage("Starting...");
        delay(1000);                     // 1 second to move your hand away

        resetDistance();                 // distance starts from zero for each run
        state = RUNNING;
        lastTick = millis();             // timer starts AFTER the delay
        driveForward();                  // car starts moving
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
    lastTick += 1000UL;          // += keeps the timing from drifting
    remaining--;
    showTime(remaining);

    if (remaining == 0) {
      stopMotors();              // car stops the moment the timer ends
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
  stopMotors();                  // make sure the car is stationary at power-up

  pinMode(LEFT_SENSOR, INPUT_PULLUP);    // pull-up keeps a clean HIGH level
  pinMode(RIGHT_SENSOR, INPUT_PULLUP);

  // Left encoder on D2: standard external interrupt
  pinMode(LEFT_ENCODER, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(LEFT_ENCODER), leftEncoderISR, RISING);

  // Right encoder on A1: pin-change interrupt
  pinMode(RIGHT_ENCODER, INPUT_PULLUP);
  PCICR  |= (1 << PCIE1);        // enable pin-change interrupts for the A0-A5 group
  PCMSK1 |= (1 << PCINT9);       // ...but only for A1 (A0 is the buttons, A2-A5 are motor pins)

  lcd.begin(16, 2);
  showSetting();
  showDistance();
}

void loop() {
  Button button = readButton();
  bool leftHit  = (digitalRead(LEFT_SENSOR)  == DETECTED);
  bool rightHit = (digitalRead(RIGHT_SENSOR) == DETECTED);
  bool newPress = (button != NONE && lastButton == NONE);

  switch (state) {
    case SETTING:
      if (newPress) handleSetting(button);
      break;

    case RUNNING:
      if (newPress && button == SELECT) {
        stopMotors();            // pause = car stops
        state = PAUSED;
        showMessage("SEL=Go  L=Stop");
      } else if (newPress && button == LEFT) {
        stopMotors();            // abort = car stops
        state = SETTING;
        showSetting();
      } else {
        updateCountdown();
        if (state == RUNNING) steer(leftHit, rightHit);   // skipped if the timer just ended
      }
      break;

    case PAUSED:
      if (newPress && button == SELECT) {
        state = RUNNING;
        lastTick = millis();     // resume with a fresh 1-second interval
        driveForward();          // car moves again
        showMessage("SEL=Pause L=Stop");
      } else if (newPress && button == LEFT) {
        state = SETTING;         // motors are already stopped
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

  if (millis() - lastDisplayDraw >= 200UL) {   // refresh 5 times a second
    lastDisplayDraw = millis();
    showDistance();
    if (SHOW_SENSOR_STATUS) showSensors(leftHit, rightHit);
  }

  lastButton = button;
  delay(20);                     // debounce
}

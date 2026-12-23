#include <LiquidCrystal.h>

// LCD keypad shield: RS, E, D4, D5, D6, D7
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// ---- L298N motor driver pins  ----
const int ENB = 11;               // PWM: speed, right motors
const int IN3 = A4;               // direction, right motors
const int IN4 = A5;
const int ENA = 3
;                // PWM: speed, left motors
const int IN1 = A2;               // direction, left motors
const int IN2 = A3;
const int MOTOR_SPEED = 150;      // left side speed (0-255)
const int MOTOR_SPEED_SLOW = 95; // right side speed, slower to correct drift

// ---- IR sensor circuits (digital outputs) ----
const int LEFT_SENSOR  = 12;      // left circuit's digital output
const int RIGHT_SENSOR = 13;      // right circuit's digital output
const int DETECTED     = LOW;    // output level when an object is detected (use LOW if inverted)
const int TURN_SPEED   = 0;       // speed of the inside wheels while turning away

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

// Sensor status display
unsigned long lastSensorDraw = 0;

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

// Chooses left/right wheel speeds from the two sensors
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

// Draws MM:SS on the top row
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

// Sensor status on the top row, right half: "L:0 R:1" (1 = object detected)
void showSensors(bool leftHit, bool rightHit) {
  lcd.setCursor(8, 0);
  lcd.print("L:");
  lcd.print(leftHit ? 1 : 0);
  lcd.print(" R:");
  lcd.print(rightHit ? 1 : 0);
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

  lcd.begin(16, 2);
  showSetting();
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

  if (millis() - lastSensorDraw >= 200UL) {   // redraw sensor status 5 times a second
    lastSensorDraw = millis();
    showSensors(leftHit, rightHit);
  }

  lastButton = button;
  delay(20);                     // debounce
}
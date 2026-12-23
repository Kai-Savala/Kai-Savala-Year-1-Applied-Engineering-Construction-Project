#include <LiquidCrystal.h>

// RS, E, D4, D5, D6, D7
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

//Declaration of buttons and states
enum Button { NONE, RIGHT, UP, DOWN, LEFT, SELECT };
enum State  { SETTING, RUNNING, PAUSED, FINISHED };

State  state      = SETTING;
Button lastButton = NONE;

// Timer setting: minutes, seconds
int values[2]        = {0, 10};      // default 00:10
const int maxVals[2] = {90, 59};
int selected = 0;                      //  1 = minutes, 2 = seconds

// Countdown
unsigned long remaining = 0;           // seconds left
unsigned long lastTick  = 0;           // millis() of the last 1-second tick

// "Time's up" blinking
unsigned long lastBlink = 0;
bool blinkOn = false;

//Voltage thresholds that differentiate each button
Button readButton() {
  int val = analogRead(A0);
  if (val < 50)  return RIGHT;
  if (val < 250) return UP;
  if (val < 450) return DOWN;
  if (val < 650) return LEFT;
  if (val < 850) return SELECT;
  return NONE;
}

unsigned long valuesToSeconds() {
  return (unsigned long)values[1] * 60UL
    + (unsigned long)values[2];
}

void printTwoDigits(unsigned long n) {
  if (n < 10) lcd.print('0');
  lcd.print(n);
}

// Draws MM:SS on the top row
void showTime(unsigned long total) {
  lcd.setCursor(0, 0);
  printTwoDigits((total / 60UL) % 60UL);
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
      selected = (selected + 1) % 3;
      break;
    case LEFT:
      selected = (selected + 2) % 3;
      break;
    case SELECT:
      remaining = valuesToSeconds();
      if (remaining > 0) {
        state = RUNNING;
        lastTick = millis();
        showTime(remaining);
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
      state = FINISHED;
      blinkOn = true;
      lastBlink = millis();
      showMessage("** TIME'S UP **");
    }
  }
}

void setup() {
  lcd.begin(16, 2);
  showSetting();
}

void loop() {
  Button button = readButton();
  bool newPress = (button != NONE && lastButton == NONE);

  switch (state) {
    case SETTING:
      if (newPress) handleSetting(button);
      break;

    case RUNNING:
      if (newPress && button == SELECT) {
        state = PAUSED;
        showMessage("SEL=Go  L=Stop");
      } else if (newPress && button == LEFT) {
        state = SETTING;
        showSetting();
      } else {
        updateCountdown();
      }
      break;

    case PAUSED:
      if (newPress && button == SELECT) {
        state = RUNNING;
        lastTick = millis();     // resume with a fresh 1-second interval
        showMessage("SEL=Pause L=Stop");
      } else if (newPress && button == LEFT) {
        state = SETTING;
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

  lastButton = button;
  delay(20);                     // debounce
}
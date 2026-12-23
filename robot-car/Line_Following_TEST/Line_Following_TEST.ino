#include <LiquidCrystal.h>

// LCD keypad shield: RS, E, D4, D5, D6, D7
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// Same pins as your main sketch
// Group A = what the main sketch calls the "left" motors
const int ENA = 3;
const int IN1 = A2;
const int IN2 = A3;
// Group B = what the main sketch calls the "right" motors
const int ENB = 11;
const int IN3 = A4;
const int IN4 = A5;

const int TEST_SPEED = 120;      // PWM value used for every step

// Runs one group in one direction for 2 seconds, then stops it for 1 second
void runGroup(const char* label, int en, int inA, int inB, bool forward) {
  lcd.clear();
  lcd.print(label);
  lcd.setCursor(0, 1);
  lcd.print(forward ? "FORWARD" : "REVERSE");

  digitalWrite(inA, forward ? HIGH : LOW);
  digitalWrite(inB, forward ? LOW : HIGH);
  analogWrite(en, TEST_SPEED);
  delay(2000);

  analogWrite(en, 0);
  digitalWrite(inA, LOW);
  digitalWrite(inB, LOW);
  delay(1000);
}

void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  lcd.begin(16, 2);
  delay(1500);                   // time to put the car down / step back
}

void loop() {
  runGroup("A: ENA IN1 IN2", ENA, IN1, IN2, true);
  runGroup("A: ENA IN1 IN2", ENA, IN1, IN2, false);
  runGroup("B: ENB IN3 IN4", ENB, IN3, IN4, true);
  runGroup("B: ENB IN3 IN4", ENB, IN3, IN4, false);
}

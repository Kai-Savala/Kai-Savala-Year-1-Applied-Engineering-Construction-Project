#include <LiquidCrystal.h>

// RS, E, D4, D5, D6, D7
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

int startHours   = 0;
int startMinutes = 0;
int startSeconds = 0;

void setup() {
  lcd.begin(16, 2);          // 16 columns, 2 rows
  lcd.setCursor(0, 0);
  lcd.print("Time:");
}

void loop() {
  unsigned long totalSeconds = millis() / 1000UL;

  unsigned long t = (unsigned long)startHours * 3600UL
                  + (unsigned long)startMinutes * 60UL
                  + startSeconds
                  + totalSeconds;

  int h = (t / 3600UL) % 24;
  int m = (t / 60UL) % 60;
  int s = t % 60;

  lcd.setCursor(0, 1);
  if (h < 10) lcd.print('0');
  lcd.print(h);
  lcd.print(':');
  if (m < 10) lcd.print('0');
  lcd.print(m);
  lcd.print(':');
  if (s < 10) lcd.print('0');
  lcd.print(s);
}
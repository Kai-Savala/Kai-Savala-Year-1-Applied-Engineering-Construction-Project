// MPU-6050 diagnostic for the LCD keypad shield (no motors, no other sensors needed)
// SELECT = next screen, LEFT = zero the yaw angle
//   Screen 0: raw accelerometer X / Y / Z in g   -> find which axis points forward and which points up
//   Screen 1: ramp angle using the constants below -> check the sign and size of the tilt
//   Screen 2: gyro yaw angle                      -> check the 360-degree spin scale
#include <LiquidCrystal.h>
#include <Wire.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

const byte  MPU_ADDR = 0x68;
// Same constants as in week3_car.ino (axis numbers: 0 = X, 1 = Y, 2 = Z). Fill in after screen 0.
const int   FWD_AXIS = 0;
const int   FWD_SIGN = -1;
const int   UP_AXIS  = 2;
const float YAW_SCALE = 1.0;
const float GYRO_SCALE = 65.5;       // LSB per deg/s at +/-500 deg/s

int16_t a[3], g[3];
float bias = 0, yaw = 0;
unsigned long lastUs = 0, lastDraw = 0, lastPress = 0;
int  screen = 0;
bool wasDown = false;
const int UP_SIGN = 1;

int16_t read16() {
  int16_t hi = Wire.read();
  int16_t lo = Wire.read();
  return (hi << 8) | lo;
}

bool readAll() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)14, (uint8_t)true) != 14) return false;
  for (int i = 0; i < 3; i++) a[i] = read16();
  read16();                          // temperature
  for (int i = 0; i < 3; i++) g[i] = read16();
  return true;
}

void writeReg(byte reg, byte val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

void show(const char* l0, const char* l1) {
  char out[17];
  snprintf(out, sizeof(out), "%-16s", l0);
  lcd.setCursor(0, 0);
  lcd.print(out);
  snprintf(out, sizeof(out), "%-16s", l1);
  lcd.setCursor(0, 1);
  lcd.print(out);
}

void setup() {
  lcd.begin(16, 2);
  Wire.begin();
  Wire.setClock(400000);
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);   // never freeze on a bad bus
#endif
  writeReg(0x6B, 0x00);              // wake up
  writeReg(0x1A, 0x03);              // low-pass filter
  writeReg(0x1B, 0x08);              // gyro +/-500 deg/s

  show("Keep still...", "");
  float sum = 0;
  int n = 0;
  for (int i = 0; i < 200; i++) {
    if (readAll()) { sum += g[UP_AXIS] / GYRO_SCALE; n++; }
    delay(5);
  }
  if (n > 0) bias = sum / n;
  lastUs = micros();
}

void loop() {
  if (readAll()) {
    unsigned long now = micros();
    float dt = (now - lastUs) / 1000000.0;
    lastUs = now;
    float rate = g[UP_AXIS] / GYRO_SCALE - bias;
    if (fabs(rate) > 0.3) yaw += rate * dt * YAW_SCALE;
  } else {
    show("MPU not found", "check SDA / SCL");
    delay(200);
    return;
  }

  // Buttons (same thresholds as the main sketch): SELECT = next screen, LEFT = zero yaw
  int val = analogRead(A0);
  bool down = (val >= 450 && val < 850);
  if (down && !wasDown && millis() - lastPress > 200) {
    lastPress = millis();
    if (val >= 650) screen = (screen + 1) % 3;   // SELECT
    else            yaw = 0;                     // LEFT
  }
  wasDown = down;

  if (millis() - lastDraw < 200) return;
  lastDraw = millis();

  char l0[17], l1[17], b1[12], b2[12];
  if (screen == 0) {
    dtostrf(a[0] / 16384.0, 5, 2, b1);
    dtostrf(a[1] / 16384.0, 5, 2, b2);
    snprintf(l0, sizeof(l0), "X%s Y%s", b1, b2);
    dtostrf(a[2] / 16384.0, 5, 2, b1);
    snprintf(l1, sizeof(l1), "Z%s", b1);
  } else if (screen == 1) {
    float f = FWD_SIGN * (float)a[FWD_AXIS];
    float u = UP_SIGN  * (float)a[UP_AXIS];
    dtostrf(atan2(f, u) * 180.0 / PI, 6, 1, b1);
    snprintf(l0, sizeof(l0), "Tilt %s deg", b1);
    snprintf(l1, sizeof(l1), "SEL = next");
  } else {
    dtostrf(yaw, 7, 1, b1);
    snprintf(l0, sizeof(l0), "Yaw %s", b1);
    snprintf(l1, sizeof(l1), "L=zero SEL=next");
  }
  show(l0, l1);
}

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_ADXL345_U.h>

// ---------- Pins ----------
constexpr int PIN_VIB = 16;                 // D0, vibration module DO

// LEFT  BTS7960 (drives 2 motors wired in parallel)
constexpr int M1A = 14, M1B = 12;           // D5 -> RPWM, D6 -> LPWM
// RIGHT BTS7960 (drives 2 motors wired in parallel)
constexpr int M2A = 0,  M2B = 2;            // D3 -> RPWM, D4 -> LPWM

// ---------- Settings ----------
constexpr int PWM_RANGE = 1000;             // analogWriteRange (1000 = 100% duty)
constexpr int PWM_MAX = 900;                // max duty allowed (90%)
constexpr int SPEED_STEP = 50;              // +/- key step
constexpr int RAMP_STEP = 25;               // duty change every 10 ms (0 -> 900 in ~0.4 s)
constexpr int WINDOW_MS = 50;               // sensor sampling window
constexpr uint32_t MOTOR_TIMEOUT_MS = 0;    // 0 = never auto-stop (runs until you send x); e.g. 2000 = stop after 2 s of silence

Adafruit_ADXL345_Unified accel(12345);
bool haveAccel = false;

int speedVal = 200;                         // default speed (40%), change with '+' / '-'
int targetL = 0, targetR = 0;               // requested duty (-900..900)
int curL = 0, curR = 0;                     // duty actually applied
int dirL = 0, dirR = 0;                     // current direction of each side (-1, 0, +1)
bool moving = false;
uint32_t lastCmdMs = 0;

// ---------- Motors ----------
void setMotor(int a, int b, int s) {
  s = constrain(s, -PWM_MAX, PWM_MAX);
  if (s >= 0) { analogWrite(a, s);  analogWrite(b, 0); }
  else        { analogWrite(a, 0);  analogWrite(b, -s); }
}

int stepToward(int cur, int tgt) {
  if (cur < tgt) return min(cur + RAMP_STEP, tgt);
  if (cur > tgt) return max(cur - RAMP_STEP, tgt);
  return cur;
}

// Soft start/stop so 4 motors do not draw a huge inrush at once
void rampTick() {
  static uint32_t last = 0;
  uint32_t now = millis();
  if (now - last < 10) return;
  last = now;

  int nl = stepToward(curL, targetL);
  int nr = stepToward(curR, targetR);
  if (nl != curL) { curL = nl; setMotor(M1A, M1B, curL); }
  if (nr != curR) { curR = nr; setMotor(M2A, M2B, curR); }
}

void drive(int l, int r) {
  targetL = l;
  targetR = r;
  dirL = (l > 0) - (l < 0);
  dirR = (r > 0) - (r < 0);
  moving = (l != 0 || r != 0);
  lastCmdMs = millis();
}

// Key 't': pulse each driver input one at a time (wheels OFF the ground!)
void testPins() {
  drive(0, 0);
  curL = curR = 0;
  setMotor(M1A, M1B, 0);
  setMotor(M2A, M2B, 0);

  const int pins[4] = {M1A, M1B, M2A, M2B};
  const char* names[4] = {"LEFT RPWM (D5)", "LEFT LPWM (D6)",
                          "RIGHT RPWM (D3)", "RIGHT LPWM (D4)"};
  for (int i = 0; i < 4; i++) {
    Serial.printf("# test %s\n", names[i]);
    analogWrite(pins[i], 400);
    uint32_t t = millis();
    while (millis() - t < 1500) yield();
    analogWrite(pins[i], 0);
    delay(300);
  }
  Serial.println("# test done");
}

// Change speed immediately, even while the rover is already moving
void applySpeed() {
  if (moving) {
    targetL = dirL * speedVal;
    targetR = dirR * speedVal;
  }
  Serial.printf("# speed=%d of %d (%d%%)\n", speedVal, PWM_RANGE, speedVal * 100 / PWM_RANGE);
}

void handleCommand(char c) {
  switch (c) {
    case 'w': drive( speedVal,  speedVal); Serial.println("# forward");  break;
    case 's': drive(-speedVal, -speedVal); Serial.println("# back");     break;
    case 'a': drive(-speedVal,  speedVal); Serial.println("# left");     break;
    case 'd': drive( speedVal, -speedVal); Serial.println("# right");    break;
    case 'q': drive( speedVal, 0);         Serial.println("# left side only");  break;
    case 'e': drive(0, speedVal);          Serial.println("# right side only"); break;
    case 'x': drive(0, 0);                 Serial.println("# stop");     break;
    case 't': testPins(); break;
    case '+': speedVal = min(PWM_MAX, speedVal + SPEED_STEP); applySpeed(); break;
    case '-': speedVal = max(0,       speedVal - SPEED_STEP); applySpeed(); break;
    case '?': Serial.printf("# speed=%d of %d (%d%%)\n", speedVal, PWM_RANGE, speedVal * 100 / PWM_RANGE); break;
    default: break;   // ignore newline and other characters
  }
}

// ---------- I2C / ADXL345 ----------
void scanI2C() {
  Serial.println("# I2C scan:");
  int n = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf("#   found 0x%02X\n", a);
      n++;
    }
  }
  if (!n) Serial.println("#   nothing found - check SDA/SCL, 3V3, GND, solder joints");
}

bool tryAccel() {
  const uint8_t addrs[] = {0x53, 0x1D};   // 0x53 = SDO to GND, 0x1D = SDO to 3V3
  for (uint8_t a : addrs) {
    if (accel.begin(a)) {
      Serial.printf("# ADXL345 found at 0x%02X\n", a);
      accel.setRange(ADXL345_RANGE_4_G);
      accel.setDataRate(ADXL345_DATARATE_100_HZ);
      return true;
    }
  }
  return false;
}

// ---------- Setup ----------
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("# boot ok");

  pinMode(PIN_VIB, INPUT);

  pinMode(M1A, OUTPUT); pinMode(M1B, OUTPUT);
  pinMode(M2A, OUTPUT); pinMode(M2B, OUTPUT);
  analogWriteRange(PWM_RANGE);
  analogWriteFreq(1000);
  setMotor(M1A, M1B, 0);
  setMotor(M2A, M2B, 0);

  Wire.begin(4, 5);   // SDA = D2, SCL = D1
  delay(100);

  scanI2C();
  haveAccel = tryAccel();
  if (!haveAccel) Serial.println("# ADXL345 not found - will keep retrying every 3 s");

  Serial.println("# Motor keys: w=fwd s=back a=left d=right q=left side e=right side x=stop t=pin test ?=show speed +/- speed (0-900)");
  Serial.println("# t_ms,ax,ay,az,amag,vib_state,vib_edges,sound_pp");
}

// ---------- Loop ----------
void loop() {
  // 1. Motor commands from the Serial Monitor / Pi
  while (Serial.available()) handleCommand(Serial.read());
  rampTick();

  // 2. Safety: stop motors if no command for a while
  if (MOTOR_TIMEOUT_MS > 0 && moving && millis() - lastCmdMs > MOTOR_TIMEOUT_MS) {
    drive(0, 0);
    Serial.println("# motor timeout - stopped");
  }

  // 3. Retry the accelerometer every 3 seconds if it was not found
  static uint32_t lastRetry = 0;
  if (!haveAccel && millis() - lastRetry > 3000) {
    lastRetry = millis();
    scanI2C();
    haveAccel = tryAccel();
    if (!haveAccel) Serial.println("# ADXL345 still not found");
  }

  // 4. Sample sound (A0) and vibration (D0) over one window
  int snMin = 1023, snMax = 0;
  int lastVib = digitalRead(PIN_VIB);
  int vibEdges = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < WINDOW_MS) {
    int s = analogRead(A0);
    if (s < snMin) snMin = s;
    if (s > snMax) snMax = s;
    int v = digitalRead(PIN_VIB);
    if (v != lastVib) { vibEdges++; lastVib = v; }
    rampTick();     // keep the ramp smooth during the sampling window
    yield();
  }

  // 5. Read accelerometer (m/s^2)
  float ax = 0, ay = 0, az = 0, mag = 0;
  if (haveAccel) {
    sensors_event_t e;
    accel.getEvent(&e);
    ax = e.acceleration.x;
    ay = e.acceleration.y;
    az = e.acceleration.z;
    mag = sqrtf(ax * ax + ay * ay + az * az);
  }

  // 6. Print one CSV line
  Serial.printf("%lu,%.2f,%.2f,%.2f,%.2f,%d,%d,%d\n",
                millis(), ax, ay, az, mag, lastVib, vibEdges, snMax - snMin);
}

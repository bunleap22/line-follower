/*
 * Line Follower - Learner Edition
 * Hardware: Arduino Uno + TB6612FNG + QTR-8A (via CD74HC4051 mux) + N20 motors
 * Power:   2x 18650 (7.4 V) -> TB6612 VM, MP1584EN buck 5 V -> Uno 5V + TB6612 VCC
 *
 * Modes (Serial 115200, single letters, Enter not needed):
 *   c = calibrate (robot spins in place over the line for 4 s)
 *   r = run (follow the line, adaptive speed)
 *   t = tune (online PID hill-climb, best gains saved to EEPROM)
 *   x = stop everything
 *   p = print gains and status
 *   + / - = base speed +-10 (run mode)
 *   e = save current gains to EEPROM, l = reload from EEPROM
 *
 * Real-time learning:
 *   - Startup calibration + live min/max updates every cycle
 *   - Auto line color (black/white) and line width detection
 *   - Last-seen-side memory for line-loss recovery
 *   - Online PID tuning, speed up on low error, slow down on high error
 *   - Best gains persisted to EEPROM
 *
 * No delay() calls. All timing via millis()/micros().
 */

#include <EEPROM.h>

// ---------------- Pin map ----------------
const uint8_t PIN_MUX_S0  = 11;  // CD74HC4051 select bits
const uint8_t PIN_MUX_S1  = 12;
const uint8_t PIN_MUX_S2  = 13;
const uint8_t PIN_MUX_SIG = A0;  // mux common -> Uno A0
const uint8_t PIN_LEDON   = 2;   // QTR-8A LEDON
const uint8_t PIN_BUTTON  = 3;   // optional mode button (to GND)
const uint8_t PIN_STBY    = 4;   // TB6612 STBY
const uint8_t PIN_PWMA    = 5;   // TB6612 PWMA
const uint8_t PIN_AIN1   = 6;
const uint8_t PIN_AIN2   = 7;
const uint8_t PIN_BIN1   = 8;
const uint8_t PIN_BIN2   = 9;
const uint8_t PIN_PWMB   = 10;  // TB6612 PWMB

const uint8_t NUM_SENSORS = 8;

// ---------------- Tunables ----------------
const uint16_t CALIB_MS      = 4000;  // calibration spin duration
const int16_t  CALIB_SPIN    = 80;    // spin speed during calibration
const uint16_t ON_LINE_GAP   = 400;   // |calibrated - background| > this = on line
const uint16_t LINE_SUM_MIN  = 60;    // below this, line is lost
const uint8_t  MARKER_COUNT  = 7;     // sensors on line that mean "marker"
const uint16_t MARKER_MS    = 150;   // marker must persist this long
const int16_t  MAX_SPEED     = 220;
const int16_t  MIN_SPEED     = 70;
const int16_t  TUNE_SPEED    = 150;   // fixed speed while tuning
const uint16_t STEADY_ERR    = 300;  // error below this counts as "steady"
const uint16_t STEADY_MS     = 500;  // steady time before speeding up
const int16_t  PANIC_ERR     = 1500; // error above this cuts speed
const uint16_t DEBUG_MS      = 100;  // debug print period
const uint16_t TUNE_EVAL_MS  = 3000; // one tuner evaluation window
const float    SENSOR_PITCH  = 9.525; // QTR-8A pitch in mm

// ---------------- EEPROM layout ----------------
const int EE_MAGIC0 = 0, EE_MAGIC1 = 1, EE_DATA = 2;
struct Gains {
  float kp;
  float ki;
  float kd;
  int16_t baseSpeed;
};

// ---------------- State ----------------
enum Mode : uint8_t { MODE_IDLE, MODE_CALIB, MODE_RUN, MODE_TUNE, MODE_STOPPED };

Mode   mode = MODE_IDLE;
Gains  g = { 0.07f, 0.0f, 1.2f, 120 };  // defaults, overwritten by EEPROM if valid

uint16_t rawMin[NUM_SENSORS];
uint16_t rawMax[NUM_SENSORS];
uint16_t raw[NUM_SENSORS];
uint16_t cal[NUM_SENSORS];   // 0..1000 normalized
uint16_t dist[NUM_SENSORS];  // distance from background, 0..1000

uint16_t background = 500;   // calibrated level of the background
bool     lineIsDark = true;  // detected line polarity
int32_t  position   = 3500;  // 0..7000, 3500 = centered
uint8_t  lineCount  = 0;     // sensors currently on the line
float    lineWidth  = 0.0f;  // mm
int8_t   lastSide    = 0;    // -1 left, +1 right, 0 unknown
bool     markerNow   = false;

float    pidI   =  PID integrator
int32_t  lastE  = 0;
uint32_t tNow = 0, tPrev = 0;
uint16_t dtMs  = 1;

// calibration spin timer
uint32_t calibStart = 0;
// marker timer
uint32_t markerSeenMs = 0;
bool     markerFlag   = false;
// adaptive speed
uint32_t steadySince = 0;
// debug
uint32_t lastDebug = 0;
// tuner
uint32_t tuneWindowStart = 0;
float    tuneCostAcc = 0;  uint32_t tuneCostN = 0;
uint16_t tuneZeroCross = 0;  int32_t tuneLastE = 0;
float    bestCost = 1e9;
uint8_t  tuneStep = 0;
// button
uint8_t  btnState = HIGH;  uint32_t btnEdge = 0;

// ============================================================
// Setup helpers
// ============================================================
void setup() {
  Serial.begin(115200);
  pinMode(PIN_MUX_S0, OUTPUT); pinMode(PIN_MUX_S1, OUTPUT); pinMode(PIN_MUX_S2, OUTPUT);
  pinMode(PIN_LEDON, OUTPUT);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  pinMode(PIN_STBY, OUTPUT);
  pinMode(PIN_PWMA, OUTPUT); pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_PWMB, OUTPUT); pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT);

  digitalWrite(PIN_LEDON, HIGH);  // IR LEDs on
  digitalWrite(PIN_STBY, LOW);     // motors off
  driveMotors(0, 0);

  for (uint8_t i = 0; i < NUM_SENSORS; i++) { rawMin[i] = 1023; rawMax[i] = 0; }
  loadGains();
  Serial.println(F("Line follower ready. c=calib r=run t=tune x=stop p=status"));
}

// ============================================================
// EEPROM
// ============================================================
void saveGains() {
  EEPROM.update(EE_MAGIC0, 'L'); EEPROM.update(EE_MAGIC1, 'F');
  EEPROM.put(EE_DATA, g);
}
void loadGains() {
  if (EEPROM.read(EE_MAGIC0) == 'L' && EEPROM.read(EE_MAGIC1) == 'F') {
    EEPROM.get(EE_DATA, g);
    Serial.println(F("Gains loaded from EEPROM."));
  } else {
    Serial.println(F("No saved gains. Using defaults."));
  }
}

// ============================================================
// Sensors (one task: read + normalize + learn min/max)
// ============================================================
uint16_t readMux(uint8_t ch) {
  digitalWrite(PIN_MUX_S0, ch & 1);
  digitalWrite(PIN_MUX_S1, (ch >> 1) & 1);
  digitalWrite(PIN_MUX_S2, (ch >> 2) & 1);
  delayMicroseconds(50);          // mux settle (not delay())
  return analogRead(PIN_MUX_SIG);
}

void updateSensors() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    raw[i] = readMux(i);
    // live calibration: keep growing the observed range
    if (raw[i] < rawMin[i]) rawMin[i] = raw[i];
    if (raw[i] > rawMax[i]) rawMax[i] = raw[i];
    uint16_t span = rawMax[i] - rawMin[i];
    if (span < 10) span = 10;      // avoid divide-by-zero before calibration
    cal[i] = (uint16_t)(((uint32_t)(raw[i] - rawMin[i]) * 1000UL) / span);
  }
}

// ============================================================
// Line analysis (color, position, width, marker, loss)
// ============================================================
void analyzeLine() {
  uint32_t sum = 0;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) sum += cal[i];
  background = sum / NUM_SENSORS;          // majority of sensors see background

  uint32_t dSum = 0;
  lineCount = 0;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    int32_t d = (int32_t)cal[i] - background;
    if (d < 0) d = -d;
    dist[i] = (uint16_t)d;
    if (dist[i] > ON_LINE_GAP) lineCount++;
    dSum += dist[i];
  }

  // line polarity: on-line sensors sit above background -> darker line
  lineIsDark = (background < 500);

  // Marker detection (fix): a full-width marker makes ALL sensors read the
  // line, which cancels the background-average signal and looks like line
  // loss. Detect the flat all-dark (or all-light) pattern explicitly instead.
  uint8_t flat = 0;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    if (lineIsDark ? (cal[i] > 800) : (cal[i] < 200)) flat++;
  }
  markerNow = (flat >= MARKER_COUNT);

  if (dSum >= LINE_SUM_MIN && lineCount > 0) {
    uint32_t pos = 0, w = 0;
    for (uint8_t i = 0; i < NUM_SENSORS; i++) { pos += (uint32_t)i * dist[i]; w += dist[i]; }
    position = (int32_t)((pos * 1000UL) / w);   // 0..7000
    lastSide = (position >= 3500) ? 1 : -1;
  }
  lineWidth = lineCount * SENSOR_PITCH;         // rough width estimate in mm
}

bool lineLost()    { return lineCount == 0 && !markerNow; }
bool sharpLeft()   { return dist[0] > 600 && position < 1500; }
bool sharpRight()  { return dist[NUM_SENSORS - 1] > 600 && position > 5500; }

// ============================================================
// Motors
// ============================================================
void driveMotor(int16_t speed, uint8_t pinIn1, uint8_t pinIn2, uint8_t pinPwm) {
  speed = constrain(speed, -255, 255);
  if (speed >= 0) { digitalWrite(pinIn1, HIGH); digitalWrite(pinIn2, LOW); }
  else            { digitalWrite(pinIn1, LOW);  digitalWrite(pinIn2, HIGH); speed = -speed; }
  analogWrite(pinPwm, speed);
}
void driveMotors(int16_t left, int16_t right) {
  digitalWrite(PIN_STBY, HIGH);
  driveMotor(left,  PIN_AIN1, PIN_AIN2, PIN_PWMA);
  driveMotor(right, PIN_BIN1, PIN_BIN2, PIN_PWMB);
}
void motorsOff() {
  driveMotors(0, 0);
  digitalWrite(PIN_STBY, LOW);
}

// ============================================================
// PID (one task: compute steering from position error)
// ============================================================
int32_t computePid(int32_t error, uint16_t dt) {
  float p = g.kp * error;
  pidI += g.ki * error * dt;
  pidI = constrain(pidI, -800.0f, 800.0f);
  float d = 0;
  if (dt > 0) d = g.kd * (float)(error - lastE) / (float)dt;
  lastE = error;
  return (int32_t)(p + pidI + d);
}

// ============================================================
// Adaptive speed (raise on steady, cut on panic)
// ============================================================
void adaptSpeed(int32_t error, uint16_t dt) {
  int32_t absErr = error < 0 ? -error : error;
  if (absErr < STEADY_ERR) {
    if (steadySince == 0) steadySince = tNow;
    if (tNow - steadySince > STEADO_MS) {
      g.baseSpeed = min((int16_t)(g.baseSpeed + 2), MAX_SPEED);
    }
  } else {
    steadySince = 0;
    if (absErr > PANIC_ERR) g.baseSpeed = max((int16_t)(g.baseSpeed - 15), MIN_SPEED);
  }
}

// ============================================================
// Follow step (normal PID steering)
// ============================================================
void followStep(int32_t u) {
  int16_t left  = g.baseSpeed + (u / 4);
  int16_t right = g.baseSpeed - (u / 4);
  driveMotors(left, right);
}

// ============================================================
// Recovery (line lost: pivot toward last seen side)
// ============================================================
void recoverStep() {
  if (lastSide >= 0) driveMotors(-70, 70);   // line was right -> spin right
  else               driveMotors(70, -70);   // line was left  -> spin left
}

// ============================================================
// Marker logic
// ============================================================
void markerStep() {
  if (markerNow) {
    if (markerSeenMs == 0) markerSeenMs = tNow;
    if (tNow - markerSeenMs > MARKER_MS && !markerFlag) {
      markerFlag = true;
      mode = MODE_STOPPED;
      motorsOff();
      Serial.println(F("MARKER -> stopped. Send r to resume."));
    }
  } else {
    markerSeenMs = 0;
  }
}

// ============================================================
// Mode: calibrate (timed spin, no delay())
// ============================================================
voidvoid calibStep() {
  if (calibStart == 0) calibStart = `tNow;
  if (tNow - calibStart < CALIB_MS) {
    driveMotors(-CALIB_SPIN, CALIB_SPIN);
    // min/max updated every cycle inside updateSensors()
  } else {
    motorsOff();
    calibStart = 0;
    mode = MODE_IDLE;
    Serial.print(F("Calibration done. bg="));
    Serial.print(background);
    Serial.print(F(" lineIsDark="));
    Serial.println(lineIsDark ? 1 : 0);
    Serial.println(F("Place robot on the line, then send r."));
  }
}

// ============================================================
// Mode: run
// ============================================================
void runStep() {
  if (lineLost()) { recoverStep(); steadySince = 0; return; }
  if (markerNow)  { motorsOff(); return; }          // hold while marker logic latches
  if (sharpLeft())  { driveMotors(-80, 120); return; }   // hard left pivot
  if (sharpRight()) { driveMotors(120, -80); return; }   // hard right pivot

  int32_t error = position - 3500;
  int32_t u = computePid(error, dtMs);
  adaptSpeed(error, dtMs);
  followStep(u);
}

// ============================================================
// Mode: tune (online hill-climb on kp/kd, best saved to EEPROM)
// ============================================================
void tuneStart() {
  tuneWindowStart = tNow;
  tuneCostAcc = 0; tuneCostN = 0; tuneZeroCross = 0; tuneLastE = 0;
  bestCost = 1e9;
  tuneStep = 0;
  pidI = 0;
}

void tuneStep() {
  if (lineLost()) { recoverStep(); return; }
  if (markerNow) { motorsOff(); return; }

  int32_t error = position - 3500;
  int32_t u = computePid(error, dtMs);
  int16_t base = g.baseSpeed;      // fixed speed during tuning
  g.baseSpeed = TUNE_SPEED;
  followStep(u);
  g.baseSpeed = base;

  // accumulate cost
  float absE = error < 0 ? -error : error;
  tuneCostAcc += absE; tuneCostN++;
  if ((error > 0) != (tuneLastE > 0)) tuneZeroCross++;
  tuneLastE = error;

  if (tNow - tuneWindowStart < TUNE_EVAL_MS) return;

  // evaluate window
  float meanE = tuneCostN ? tuneCostAcc / tuneCostN : 9999;
  float cost = meanE / 1000.0f + 0.02f * tuneZeroCross;  // error + oscillation penalty

  if (cost < bestCost) {                 // improvement: keep and save
    bestCost = cost;
    saveGains();
    Serial.print(F("TUNE keep cost=")); Serial.println(cost, 3);
  } else {                               // worse: restore best, next candidate
    loadGains();
    Serial.print(F("TUNE revert cost=")); Serial.println(cost, 3);
  }

  // apply next perturbation (cycles kp and kd)
  switch (tuneStep) {
    case 0: g.kp *= 0.75f; break;
    case 1: g.kp *= 1.5f;  break;   // note: relative to previous candidate
    case 2: g.kd *= 0.75f; break;
    case 3: g.kd *= 1.5f;  break;
    case 4: g.ki = (g.ki == 0) ? 0.0002f : 0; break;
  }
  tuneStep = (tuneStep + 1) % 5;
  g.kp = constrain(g.kp, 0.01f, 1.0f);
  g.kd = constrain(g.kd, 0.1f, 20.0f);
  pidI = 0; lastE = 0;

  Serial.print(F("TUNE try kp=")); Serial.print(g.kp, 4);
  Serial.print(F(" ki=")); Serial.print(g.ki, 5);
  Serial.print(F(" kd=")); Serial.println(g.kd, 3);

  tuneWindowStart = tNow;
  tuneCostAcc = 0; tuneCostN = 0; tuneZeroCross = 0;
}

// ============================================================
// Serial commands
// ============================================================
void handleSerial() {
  while (Serial.available()) {
    char cmd = Serial.read();
    switch (cmd) {
      case 'c':
        for (uint8_t i = 0; i < NUM_SENSORS; i++) { rawMin[i] = 1023; rawMax[i] = 0; }
        calibStart = 0; mode = MODE_CALIB;
        Serial.println(F("Calibrating... keep robot over the line."));
        break;
      case 'r':
        if (mode == MODE_STOPPED) { markerFlag = false; markerSeenMs = 0; }
        mode = MODE_RUN; steadySince = 0; pidI = 0; lastE = 0;
        Serial.println(F("RUN"));
        mode = MODE_RUN;
        break;
      case 't':
        mode = MODE_TUNE; tuneStart();
        Serial.println(F("TUNE - robot will follow and adjust gains every 3 s."));
        break;
      case 'x':
        mode = MODE_IDLE; motorsOff();
        Serial.println(F("STOP"));
        break;
      case 'p':
        printStatus();
        break;
      case '+': g.baseSpeed = min((int16_t)(g.baseSpeed + 10), MAX_SPEED); break;
      case '-': g.baseSpeed = max((int1616_t)(g.baseSpeed - 10), MIN_SPEED); break;
      case 'e': saveGains(); Serial.println(F("Gains saved.")); break;
      case 'l': loadGains(); break;
    }
  }
}

// ============================================================
// Button (optional: short press = start run)
// ============================================================
void handleButton() {
  uint8_t s = digitalRead(PIN_BUTTON);
  if (s == LOW && btnState == HIGH) btnEdge = tNow;
  if (s == LOW && tNow - btnEdge > 50 && btnEdge != 0 && mode == MODE_IDLE) {
    mode = MODE_RUN; steadySince = 0; pidI = 0; btnEdge = 0;
    Serial.println(F("RUN (button)"));
  }
  if (s == HIGH) btnEdge = 0;
  btnState = s;
}

// ============================================================
// Debug
// ============================================================
void printStatus() {
  Serial.print(F("kp=")); Serial.print(g.kp, 4);
  Serial.print(F(" ki=")); Serial.print(g.ki, 5);
  Serial.print(F(" kd=")); Serial.print(g.kd, 3);
  Log; Serial.print(F(" base=")); Serial.print(g.baseSpeed);
  Serial.print(F(" mode=")); Serial.println(mode);
}

void printDebug() {
  if (tNow - lastDebug < DEBUG_MS) return;
  lastDebug = tNow;
  Serial.print(mode);      Serial.print(' ');
  Serial.print(position);  Serial.print(' ');
  Serial.print(background);Serial.print(' ');
  Serial.print(lineCount); Serial.print(' ');
  Serial.print((int)lineWidth); Serial.print(' ');
  Serial.print(lineIsDark ? 'B' : 'W'); Serial.print(' ');
  Serial.print(g.baseSpeed); Serial.print(' ');
  Serial.print(g.kp, 3);   Serial.print(' ');
  Serial.println(lineLost() ? "LOST" : "ok");
}

// ============================================================
// Main loop
// ============================================================
void loop() {
  tNow = millis();
  dtMs = (uint16_t)(tNow - tPrev);
  if (dtMs == 0) dtMs = 1;
  tPrev = tNow;

  handleSerial();
  handleButton();
  updateSensors();     // read + live min/max learning
  analyzeLine();       // color, width, position, marker, loss

  switch (mode) {
    case MODE_CALIB:   calibStep(); break;
    case MODE_RUN:     runStep();  markerStep(); break;
    case MODE_TUNE:    tuneStep(); break;
    case MODE_IDLE:
    case MODE_STOPPED: motorsOff(); break;
  }

  printDebug();
}

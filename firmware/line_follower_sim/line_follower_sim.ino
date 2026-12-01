/*
 * Line Follower - Simulator Edition (Wokwi)
 * Same logic as firmware/line_follower, with SIM=true the sensors are synthetic:
 *   - Slide potentiometer on A1 = line position under the bar (0..7000)
 *   - Slide switch on A2 = stop marker (HIGH = whole bar on the line)
 * See diagram.json in this folder for the Wokwi wiring.
 *
 * Set SIM=false for the real robot (TB6612 + QTR-8A via CD74HC4051 mux).
 *
 * Modes (Serial 115200, single letters):
 *   c = calibrate   r = run   t = tune   x = stop
 *   p = print status  +/- = base speed  e = save gains  l = load gains
 */

#include <EEPROM.h>

// ---------------- Pin map (real hardware) ----------------
const uint8_t PIN_MUX_S0  = 11;
const uint8_t PIN_MUX_S1  = 12;
const uint8_t PIN_MUX_S2  = 13;
const uint8_t PIN_MUX_SIG = A0;
const uint8_t PIN_LEDON   = 2;
const uint8_t PIN_BUTTON  = 3;
const uint8_t PIN_STBY    = 4;
const uint8_t PIN_PWMA    = 5;
const uint8_t PIN_AIN1   = 6;
const uint8_t PIN_AIN2   = 7;
const uint8_t PIN_BIN1   = 8;
const uint8_t PIN_BIN2   = 9;
const uint8_t PIN_PWMB   = 10;

// ---------------- Simulator (Wokwi) ----------------
// true = run in Wokwi, false = real robot.
// Wiring: slide pot on A1 = line position (0..7000).
//         slide switch on A2 = marker (HIGH = all sensors on line).
const bool SIM = true;
const uint8_t PIN_SIM_POT    = A1;
const uint8_t PIN_SIM_MARKER = A2;
bool markerNow = false;

const uint8_t NUM_SENSORS = 8;

// ---------------- Tunables ----------------
const uint16_t CALIB_MS      = 4000;
const int16_t  CALIB_SPIN    = 80;
const uint16_t ON_LINE_GAP   = 400;
const uint16_t LINE_SUM_MIN  = 60;
const uint8_t  MARKER_COUNT  = 7;
const uint16_t MARKER_MS    = 150;
const int16_t  MAX_SPEED     = 220;
const int16_t  MIN_SPEED     = 70;
const int16_t  TUNE_SPEED    = 150;
const uint16_t STEADY_ERR    = 300;
const uint16_t STEADY_MS     = 500;
const int16_t  PANIC_ERR     = 1500;
const uint16_t DEBUG_MS      = 100;
const uint16_t TUNE_EVAL_MS  = 3000;
const float    SENSOR_PITCH  = 9.525;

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
Gains  g = { 0.07f, 0.0f, 1.2f, 120 };

uint16_t rawMin[NUM_SENSORS];
uint16_t rawMax[NUM_SENSORS];
uint16_t raw[NUM_SENSORS];
uint16_t cal[NUM_SENSORS];
uint16_t dist[NUM_SENSORS];

uint16_t background = 500;
bool     lineIsDark = true;
int32_t  position   = 3500;
uint8_t  lineCount  = 0;
float    lineWidth  = 0.0f;
int8_t   lastSide    = 0;

float    pidI   = 0;
int32_t  lastE  = 0;
uint32_t tNow = 0, tPrev = 0;
uint16_t dtMs  = 1;

uint32_t calibStart = 0;
uint32_t markerSeenMs = 0;
bool     markerFlag   = false;
uint32_t steadySince = 0;
uint32_t lastDebug = 0;
uint32_t tuneWindowStart = 0;
float    tuneCostAcc = 0;  uint32_t tuneCostN = 0;
uint16_t tuneZeroCross = 0;  int32_t tuneLastE = 0;
float    bestCost = 1e9;
uint8_t  tuneStep = 0;
uint8_t  btnState = HIGH;  uint32_t btnEdge = 0;

// ============================================================
// Setup
// ============================================================
void setup() {
  Serial.begin(115200);
  pinMode(PIN_MUX_S0, OUTPUT); pinMode(PIN_MUX_S1, OUTPUT); pinMode(PIN_MUX_S2, OUTPUT);
  pinMode(PIN_LEDON, OUTPUT);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  pinMode(PIN_STBY, OUTPUT);
  pinMode(PIN_PWMA, OUTPUT); pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_PWMB, OUTPUT); pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT);
  if (SIM) { pinMode(PIN_SIM_POT, INPUT); pinMode(PIN_SIM_MARKER, INPUT); }

  digitalWrite(PIN_LEDON, HIGH);
  digitalWrite(PIN_STBY, LOW);
  driveMotors(0, 0);

  for (uint8_t i = 0; i < NUM_SENSORS; i++) { rawMin[i] = 1023; rawMax[i] = 0; }
  loadGains();
  Serial.println(F("Line follower SIM ready. c=calib r=run t=tune x=stop p=status"));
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
// Sensors
// ============================================================
uint16_t readMux(uint8_t ch) {
  digitalWrite(PIN_MUX_S0, ch & 1);
  digitalWrite(PIN_MUX_S1, (ch >> 1) & 1);
  digitalWrite(PIN_MUX_S2, (ch >> 2) & 1);
  delayMicroseconds(50);
  return analogRead(PIN_MUX_SIG);
}

void normalizeChannel(uint8_t i) {
  if (raw[i] < rawMin[i]) rawMin[i] = raw[i];
  if (raw[i] > rawMax[i]) rawMax[i] = raw[i];
  uint16_t span = rawMax[i] - rawMin[i];
  if (span < 10) span = 10;
  cal[i] = (uint16_t)(((uint32_t)(raw[i] - rawMin[i]) * 1000UL) / span);
}

void updateSensors() {
  if (SIM) {
    // Synthetic line: pot wiper = line center, 0..1023 -> 0..7000
    int32_t lineCenter = ((int32_t)analogRead(PIN_SIM_POT) * 7000L) / 1023;
    bool simMarker = analogRead(PIN_SIM_MARKER) > 512;
    for (uint8_t i = 0; i < NUM_SENSORS; i++) {
      int32_t d = abs((int32_t)i * 1000 - lineCenter);
      if (simMarker)       raw[i] = 900;  // whole bar on the line
      else if (d < 600)    raw[i] = 900;  // on line
      else if (d < 1000)   raw[i] = 500;  // edge
      else                 raw[i] = 100;  // background
      normalizeChannel(i);
    }
    markerNow = simMarker;
  } else {
    for (uint8_t i = 0; i < NUM_SENSORS; i++) {
      raw[i] = readMux(i);
      normalizeChannel(i);
    }
  }
}

// ============================================================
// Line analysis
// ============================================================
void analyzeLine() {
  uint32_t sum = 0;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) sum += cal[i];
  background = sum / NUM_SENSORS;

  uint32_t dSum = 0;
  lineCount = 0;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    int32_t d = (int32_t)cal[i] - background;
    if (d < 0) d = -d;
    dist[i] = (uint16_t)d;
    if (dist[i] > ON_LINE_GAP) lineCount++;
    dSum += dist[i];
  }

  lineIsDark = (background < 500);

  // Marker fix (real hardware): flat all-dark or all-light pattern = marker,
  // not a lost line. Background-average logic cancels itself on full markers.
  if (!SIM) {
    uint8_t flat = 0;
    for (uint8_t i = 0; i < NUM_SENSORS; i++) {
      if (lineIsDark ? (cal[i] > 800) : (cal[i] < 200)) flat++;
    }
    markerNow = (flat >= MARKER_COUNT);
  }

  if (dSum >= LINE_SUM_MIN && lineCount > 0) {
    uint32_t pos = 0, w = 0;
    for (uint8_t i = 0; i < NUM_SENSORS; i++) { pos += (uint32_t)i * dist[i]; w += dist[i]; }
    position = (int32_t)((pos * 1000UL) / w);
    lastSide = (position >= 3500) ? 1 : -1;
  }
  lineWidth = lineCount * SENSOR_PITCH;
}

bool lineLost()    { return lineCount == 0 && !markerNow; }
bool markerSeen()  { return markerNow; }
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
// PID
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
// Adaptive speed
// ============================================================
void adaptSpeed(int32_t error, uint16_t dt) {
  int32_t absErr = error < 0 ? -error : error;
  if (absErr < STEADY_ERR) {
    if (steadySince == 0) steadySince = tNow;
    if (tNow - steadySince > STEADY_MS) {
      g.baseSpeed = min((int16_t)(g.baseSpeed + 2), MAX_SPEED);
    }
  } else {
    steadySince = 0;
    if (absErr > PANIC_ERR) g.baseSpeed = max((int16_t)(g.baseSpeed - 15), MIN_SPEED);
  }
}

// ============================================================
// Follow / recovery / marker
// ============================================================
void followStep(int32_t u) {
  int16_t left  = g.baseSpeed + (u / 4);
  int16_t right = g.baseSpeed - (u / 4);
  driveMotors(left, right);
}

void recoverStep() {
  if (lastSide >= 0) driveMotors(-70, 70);
  else               driveMotors(70, -70);
}

void markerStep() {
  if (markerSeen()) {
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
// Mode: calibrate
// ============================================================
void calibStep() {
  if (calibStart == 0) calibStart = tNow;
  if (tNow - calibStart < CALIB_MS) {
    driveMotors(-CALIB_SPIN, CALIB_SPIN);
  } else {
    motorsOff();
    calibStart = 0;
    mode = MODE_IDLE;
    Serial.print(F("Calibration done. bg="));
    Serial.print(background);
    Serial.print(F(" lineIsDark="));
    Serial.println(lineIsDark ? 1 : 0);
    Serial.print(F("Place robot on the line, then send r."));
  }
}

// ============================================================
// Mode: run
// ============================================================
void runStep() {
  if (lineLost()) { recoverStep(); steadySince = 0; return; }
  if (sharpLeft())  { driveMotors(-80, 120); return; }
  if (sharpRight()) { driveMotors(120, -80); return; }

  int32_t error = position - 3500;
  int32_t u = computePid(error, dtMs);
  adaptSpeed(error, dtMs);
  followStep(u);
}

// ============================================================
// Mode: tune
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

  int32_t error = position - 3500;
  int32_t u = computePid(error, dtMs);
  int16_t base = g.baseSpeed;
  g.baseSpeed = TUNE_SPEED;
  followStep(u);
  g.baseSpeed = base;

  float absE = error < 0 ? -error : error;
  tuneCostAcc += absE; tuneCostN++;
  if ((error > 0) != (tuneLastE > 0)) tuneZeroCross++;
  tuneLastE = error;

  if (tNow - tuneWindowStart < TUNE_EVAL_MS) return;

  float meanE = tuneCostN ? tuneCostAcc / tuneCostN : 9999;
  float cost = meanE / 1000.0f + 0.02f * tuneZeroCross;

  if (cost < bestCost) {
    bestCost = cost;
    saveGains();
    Serial.print(F("TUNE keep cost=")); Serial.println(cost, 3);
  } else {
    loadGains();
    Serial.print(F("TUNE revert cost=")); Serial.println(cost, 3);
  }

  switch (tuneStep) {
    case 0: g.kp *= 0.75f; break;
    case 1: g.kp *= 1.5f;  break;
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
        Serial.println(F("Calibrating... sweep the pot / spin the robot over the line."));
        break;
      case 'r':
        if (mode == MODE_STOPPED) { markerFlag = false; markerSeenMs = 0; }
        mode = MODE_RUN; steadySince = 0; pidI = 0; lastE = 0;
        Serial.println(F("RUN"));
        break;
      case 't':
        mode = MODE_TUNE; tuneStart();
        Serial.println(F("TUNE - robot follows and adjusts gains every 3 s."));
        break;
      case 'x':
        mode = MODE_IDLE; motorsOff();
        Serial.println(F("STOP"));
        break;
      case 'p':
        printStatus();
        break;
      case '+': g.baseSpeed = min((int16_t)(g.baseSpeed + 10), MAX_SPEED); break;
      case '-': g.baseSpeed = max((int16_t)(g.baseSpeed - 10), MIN_SPEED); break;
      case 'e': saveGains(); Serial.println(F("Gains saved.")); break;
      case 'l': loadGains(); break;
    }
  }
}

// ============================================================
// Button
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
  Serial.print(F(" base=")); Serial.print(g.baseSpeed);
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
  updateSensors();
  analyzeLine();

  switch (mode) {
    case MODE_CALIB:   calibStep(); break;
    case MODE_RUN:     runStep();  markerStep(); break;
    case MODE_TUNE:    tuneStep(); break;
    case MODE_IDLE:
    case MODE_STOPPED: motorsOff(); break;
  }

  printDebug();
}

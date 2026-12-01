#include "modes.h"
#include "motors.h"
#include "pid.h"
#include "line.h"
#include "eeprom_gains.h"

// Marker logic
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

// Mode: calibrate (timed spin, no delay())
void calibStep() {
  if (calibStart == 0) calibStart = tNow;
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

// Mode: run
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

// Mode: tune (online hill-climb on kp/kd, best saved to EEPROM)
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

// Button (optional: short press = start run)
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

#pragma once
#include <Arduino.h>
#include <EEPROM.h>

// Pin map
const uint8_t PIN_MUX_S0  = 11;  // CD74HC4051 select bits
const uint8_t PIN_MUX_S1  = 12;
const uint8_t PIN_MUX_S2  = 13;
const uint8_t PIN_MUX_SIG = A0;  // mux common -> Uno A0
const uint8_t PIN_LEDON   = 2;   // QTR-8A LEDON
const uint8_t PIN_BUTTON  = 3;   // optional mode button (to GND)
const uint8_t PIN_STBY    = 4;   // TB6612 STBY
const uint8_t PIN_PWMA    = 5;   // TB6612 PWMA
const uint8_t PIN_AIN1    = 6;
const uint8_t PIN_AIN2    = 7;
const uint8_t PIN_BIN1    = 8;
const uint8_t PIN_BIN2    = 9;
const uint8_t PIN_PWMB    = 10;  // TB6612 PWMB

const uint8_t NUM_SENSORS = 8;

// Tunables
const uint16_t CALIB_MS     = 4000;  // calibration spin duration
const int16_t  CALIB_SPIN   = 80;    // spin speed during calibration
const uint16_t ON_LINE_GAP  = 400;   // |calibrated - background| > this = on line
const uint16_t LINE_SUM_MIN = 60;    // below this, line is lost
const uint8_t  MARKER_COUNT = 7;     // sensors on line that mean "marker"
const uint16_t MARKER_MS    = 150;   // marker must persist this long
const int16_t  MAX_SPEED    = 220;
const int16_t  MIN_SPEED    = 70;
const int16_t  TUNE_SPEED   = 150;    // fixed speed while tuning
const uint16_t STEADY_ERR   = 300;   // error below this counts as "steady"
const uint16_t STEADY_MS    = 500;   // steady time before speeding up
const int16_t  PANIC_ERR    = 1500;  // error above this cuts speed
const uint16_t DEBUG_MS     = 100;   // debug print period
const uint16_t TUNE_EVAL_MS = 3000;  // one tuner evaluation window
const float    SENSOR_PITCH = 9.525; // QTR-8A pitch in mm

// EEPROM layout
const int EE_MAGIC0 = 0, EE_MAGIC1 = 1, EE_DATA = 2;

struct Gains {
  float kp;
  float ki;
  float kd;
  int16_t baseSpeed;
};

enum Mode : uint8_t { MODE_IDLE, MODE_CALIB, MODE_RUN, MODE_TUNE, MODE_STOPPED };

// Shared state (definitions live in config.cpp)
extern Mode     mode;
extern Gains    g;
extern uint16_t rawMin[NUM_SENSORS];
extern uint16_t rawMax[NUM_SENSORS];
extern uint16_t raw[NUM_SENSORS];
extern uint16_t cal[NUM_SENSORS];   // 0..1000 normalized
extern uint16_t dist[NUM_SENSORS];  // distance from background, 0..1000
extern uint16_t background;        // calibrated level of the background
extern bool     lineIsDark;        // detected line polarity
extern int32_t  position;          // 0..7000, 3500 = centered
extern uint8_t  lineCount;         // sensors currently on the line
extern float    lineWidth;         // mm
extern int8_t   lastSide;          // -1 left, +1 right, 0 unknown
extern bool     markerNow;
extern float    pidI;              // PID integrator
extern int32_t  lastE;
extern uint32_t tNow;
extern uint32_t tPrev;
extern uint16_t dtMs;
extern uint32_t calibStart;        // calibration spin timer
extern uint32_t markerSeenMs;     // marker timer
extern bool     markerFlag;
extern uint32_t steadySince;       // adaptive speed timer
extern uint32_t lastDebug;
extern uint32_t tuneWindowStart;  // tuner window timer
extern float    tuneCostAcc;
extern uint32_t tuneCostN;
extern uint16_t tuneZeroCross;
extern int32_t  tuneLastE;
extern float    bestCost;
extern uint8_t  tuneStep;
extern uint8_t  btnState;
extern uint32_t btnEdge;

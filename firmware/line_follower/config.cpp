#include "config.h"

// Shared state definitions (single instance of everything declared in config.h)
Mode     mode = MODE_IDLE;
Gains    g = { 0.07f, 0.0f, 1.2f, 120 };  // defaults, overwritten by EEPROM if valid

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
int8_t   lastSide   = 0;
bool     markerNow  = false;

float    pidI  = 0;
int32_t  lastE = 0;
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

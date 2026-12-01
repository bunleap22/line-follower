#include "sensors.h"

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

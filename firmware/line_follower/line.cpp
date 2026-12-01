#include "line.h"

// Line analysis (color, position, width, marker, loss)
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

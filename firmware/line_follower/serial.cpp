#include "serial.h"
#include "motors.h"
#include "line.h"
#include "modes.h"
#include "eeprom_gains.h"

// Serial commands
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
      case '-': g.baseSpeed = max((int16_t)(g.baseSpeed - 10), MIN_SPEED); break;
      case 'e': saveGains(); Serial.println(F("Gains saved.")); break;
      case 'l': loadGains(); break;
    }
  }
}

// Debug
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

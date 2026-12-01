/*
 * Line Follower - Learner Edition (multi-file)
 * Hardware: Arduino Uno + TB6612FNG + QTR-8A (via CD74HC4051 mux) + N20 motors
 * Power:   2x 18650 (7.4 V) -> TB6612 VM, MP1584EN buck 5 V -> Uno 5V + TB6612 VCC
 *
 * Modules:
 *   config.h/.cpp  - pins, tunables, shared state
 *   sensors.*       - mux read + live min/max calibration
 *   line.*          - position, color, width, marker, loss detection
 *   motors.*        - TB6612 drive
 *   pid.*           - PID + adaptive speed + recovery steering
 *   modes.*         - calibrate / run / tune / marker / button
 *   serial.*        - commands + debug output
 *
 * Modes (Serial 115200, single letters, Enter not needed):
 *   c = calibrate   r = run   t = tune   x = stop   p = status
 *   + / - = base speed +-10   e = save gains   l = load gains
 */

#include "config.h"
#include "sensors.h"
#include "line.h"
#include "motors.h"
#include "pid.h"
#include "modes.h"
#include "serial.h"
#include "eeprom_gains.h"

// Setup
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

// Main loop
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

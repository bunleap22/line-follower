#include "motors.h"

// Motors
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

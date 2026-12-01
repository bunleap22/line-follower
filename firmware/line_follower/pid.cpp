#include "pid.h"
#include "motors.h"

// PID (one task: compute steering from position error)
int32_t computePid(int32_t error, uint16_t dt) {
  float p = g.kp * error;
  pidI += g.ki * error * dt;
  pidI = constrain(pidI, -800.0f, 800.0f);
  float d = 0;
  if (dt > 0) d = g.kd * (float)(error - lastE) / (float)dt;
  lastE = error;
  return (int32_t)(p + pidI + d);
}

// Adaptive speed (raise on steady, cut on panic)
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

// Follow step (normal PID steering)
void followStep(int32_t u) {
  int16_t left  = g.baseSpeed + (u / 4);
  int16_t right = g.baseSpeed - (u / 4);
  driveMotors(left, right);
}

// Recovery (line lost: pivot toward last seen side)
void recoverStep() {
  if (lastSide >= 0) driveMotors(-70, 70);   // line was right -> spin right
  else               driveMotors(70, -70);   // line was left  -> spin left
}

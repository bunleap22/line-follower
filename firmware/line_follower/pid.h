#pragma once
#include "config.h"

// PID (one task: compute steering from position error)
int32_t computePid(int32_t error, uint16_t dt);

// Adaptive speed (raise on steady, cut on panic)
void adaptSpeed(int32_t error, uint16_t dt);

// Follow step (normal PID steering)
void followStep(int32_t u);

// Recovery (line lost: pivot toward last seen side)
void recoverStep();

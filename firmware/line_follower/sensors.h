#pragma once
#include "config.h"

// Sensors (one task: read + normalize + learn min/max)
void updateSensors();
uint16_t readMux(uint8_t ch);

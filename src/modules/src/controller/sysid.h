#pragma once
#include <stdbool.h>
#include "stabilizer_types.h"
bool sysidTableMode(void);
void sysidAddTorque(float V[4]);
void sysidTable(control_t *control, const setpoint_t *setpoint, const stabilizerStep_t step);
void sysidAddToCounts(control_t *control);
#ifndef WHEEL_CONTROL_H
#define WHEEL_CONTROL_H

#include <stdint.h>

int wheel_delta(uint16_t current, uint16_t previous);
int even_parity(uint16_t value);
float wheel_rpm(int delta, unsigned elapsed_ms);
unsigned wheel_pi(float error, unsigned elapsed_ms, float *integral);

#endif

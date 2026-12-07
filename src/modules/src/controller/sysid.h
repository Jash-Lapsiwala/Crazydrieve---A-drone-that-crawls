#pragma once
#include <stdbool.h>
#include "stabilizer_types.h"
bool sysidTableMode(void);
void sysidAddTorque(float V[4]);
void sysidTable(control_t *control, const setpoint_t *setpoint, const state_t *state, const stabilizerStep_t step);
// Full-range pitch (deg) from the estimator quaternion: same sign as state->attitude.pitch,
// but keeps going past +-90 deg instead of folding back. Unwrapped so it never jumps 180 -> -180.
// *prev holds the last output; reset = true restarts from the current reading.
float contPitchDeg(const state_t *state, float *prev, bool reset);
// Table mixer (force mode), shared by sysid mode 1 and ADRC so both see the same plant:
//   m1 = f + v - s     m4 = f - v + s      front pair: fixed base f (param tableMix.front)
//   m2 = u - v - s     m3 = u + v + s      rear pair:  pitch command u
// u = pitch (rear pair), v = yaw (diagonals), s = roll (left/right). v and s cancel within each
// front/rear pair, so they add no pitch torque. Signs of v and s are not verified yet: pass 0 for now.
// Writes control->normalizedForces, returns the rear-pair u actually applied
// (mean of m2, m3 after clip to 0..1 + deadzone) for the pitch observer.
float tableMix(control_t *control, float u, float v, float s);

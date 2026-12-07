#pragma once
#include <stdbool.h>
#include "stabilizer_types.h"
bool sysidTableMode(void);
void sysidAddTorque(float V[4]);
void sysidTable(control_t *control, const setpoint_t *setpoint, const sensorData_t *sensors,
                const state_t *state, const stabilizerStep_t step);
// Full-range pitch (deg) from the estimator quaternion: same sign as state->attitude.pitch,
// but keeps going past +-90 deg instead of folding back. Unwrapped so it never jumps 180 -> -180.
// *prev holds the last output; reset = true restarts from the current reading.
float contPitchDeg(const state_t *state, float *prev, bool reset);
// Table mixer (force mode), shared by sysid mode 1 and ADRC so both see the same plant:
//   m1 = f     + v - s     m4 = f     - v + s      front pair: fixed base f (param tableMix.front)
//   m2 = u + d - v - s     m3 = u - d + v + s      rear pair:  pitch command u, steering d
// u = pitch (rear pair), d = steering (rear pair only: m2 up, m3 down;
// + = turn LEFT, same sign as heading psi, from geometry: not yet confirmed by a pulse test), v = yaw (diagonals),
// s = roll (left/right). Pass v = s = 0: they would also drive the front pair, and are unverified.
// Limits (both rear motors stay in [deadzone, tableMix.mMax]):
//   tableMix.steerFirst = 0: pitch first, d gets the room left over (pitch mean untouched).
//   tableMix.steerFirst = 1: steering first at the top end, u is lowered so u + |d| <= mMax;
//                            at the bottom end d still shrinks so u - |d| >= deadzone.
// Writes control->normalizedForces, returns what m2, m3 actually do (after limits, clip, deadzone):
//   .u = (m2 + m3) / 2 for the pitch observer (lower than the u passed in when steering took priority),  .d = (m2 - m3) / 2 = steering really applied.
typedef struct { float u; float d; } tableApplied_t;
tableApplied_t tableMix(control_t *control, float u, float d, float v, float s);
// Heading rate (turn rate seen from above), deg/s: the z and x gyros recombined for tilt theta
// (theta = ADRC/sysid theta, rad, 0 = flat). Checked against the logged yaw in adrc_20261207_134808.
float headingRateDps(const sensorData_t *sensors, float thetaRad);
// Steering pulse for ADRC: returns sysid.dD while a pulse (triggered by sysid.go) is running, else 0.
// Call once per 500 Hz tick. Lets b_psi be measured while ADRC holds pitch.
float sysidSteerPulse(void);

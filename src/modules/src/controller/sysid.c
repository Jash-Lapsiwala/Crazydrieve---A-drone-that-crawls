#include <math.h>
#include "sysid.h"
#include "attitude_controller.h"   // ATTITUDE_RATE
#include "platform_defaults.h"    // THRUST_MIN, THRUST_MAX
#include "math3d.h"               // degrees()
#include "param.h"
#include "log.h"

// Motor commands are normalizedForces (0..1 per motor, = fraction of THRUST_MAX newtons;
// the firmware's battery compensation turns that into PWM).
// Table mode (see tableMix): the rear pair m2,m3 gets the pitch command u; the front pair m1,m4 gets a
// fixed base f (0 = off). The drone pivots on the m1/m4 edge, so m1/m4 add ~no pitch torque; f exists so
// a later yaw/roll loop can push those motors both ways.
// +u -> +gyro.y -> +theta (theta = -pitch).
#define DEADZONE (THRUST_MIN / THRUST_MAX)   // ~0.107; below this the firmware turns a motor off
#define DZ_ROOM  (DEADZONE + 0.001f)          // steering limits keep this much above it, so rounding can't switch a motor off

static float    front = 0.0f; // tableMix.front: base f on m1,m4, 0..1. Keep 0 or > DEADZONE (+ room for |v|,|s| later)
static float    mMax  = 1.0f; // tableMix.mMax: cap on each rear motor with pitch + steering together (0..1).
                              // The pitch-only cap is separate (adrc.uMax), so steering keeps room above it.
static uint8_t  steerFirst = 0; // tableMix.steerFirst: 0 = pitch first (steering gets the room left over),
                                // 1 = steering first at the TOP end: if u + |d| > mMax, u is lowered to fit d.
                                // Less thrust -> less forward push -> slower: a speed limit that acts only when
                                // steering runs out. The bottom end (deadzone) stays pitch first in both modes.

static uint8_t  mode = 0; // 0: sysid off, 1: table open-loop, 2: pulse on top of LQR (MODE 2 NOT READY YET)
static float    thrust = 0.3f; // mode 1: base command on m2,m3 between pulses, 0..1: spinning, but too low to lift
static float    dY = 0.0f; // mode 1: pulse step on m2,m3: u = thrust + dY during the pulse
static float    dD = 0.0f; // steering pulse: delta = dD during the pulse (m2 = u + delta, m3 = u - delta; + = left).
                           // Fires in mode 1 AND under ADRC (sysidSteerPulse), so b_psi can be measured while ADRC holds pitch
static float    tauX = 0, tauY = 0; // mode 2: pulse size, N*m (LQR works in N*m)
static uint16_t pulseMs = 300; // pulse length (ms)
static uint8_t  go = 0; // host (computer) sets 1 -> one pulse; firmware clears it

static uint32_t ticksLeft = 0;
static float appU; // logged, mode 1: u actually applied on m2,m3 (after clip + deadzone)
static float cmdD, appD; // logged, mode 1: steering delta commanded / actually applied (after limits + deadzone)
static float headingRateC;    // logged, mode 1: heading rate, deg/s (see headingRateDps)
static float appTauX, appTauY; // logged, mode 2: torque applied (LQR + pulse)
static float thetaC;            // logged, mode 1: theta = -contPitchDeg, deg (ADRC convention, full range)
static float pitchPrev;         // unwrap memory for thetaC
static bool  tableWasOn = false;

bool sysidTableMode(void) {
  if (mode != 1) { tableWasOn = false; }  // restart the unwrap next time mode 1 starts
  return mode == 1;
}

float contPitchDeg(const state_t *state, float *prev, bool reset) {
  const quaternion_t q = state->attitudeQuaternion;
  // atan2 of the two body-frame components of "up" (nose and top): sign of the top
  // component tells 85 deg from 95 deg, which asin (attitude.pitch) can't.
  const float p = degrees(atan2f(2.0f * (q.x * q.z - q.w * q.y),
                                 1.0f - 2.0f * (q.x * q.x + q.y * q.y)));
  if (reset) { *prev = p; return p; }
  float d = p - *prev;
  d -= 360.0f * roundf(d / 360.0f);
  *prev += d;
  return *prev;
}

static bool pulseTick(void) {
  if (go) { ticksLeft = (uint32_t)pulseMs * ATTITUDE_RATE / 1000; go = 0; }
  if (ticksLeft) { ticksLeft--; return true; }
  return false;
}

void sysidAddTorque(float V[4]) { // called by controllerLqr at 500 Hz, to add pulse command on top of hover
  if (mode == 2 && pulseTick()) { V[1] += tauX; V[2] += tauY; }
  appTauX = V[1]; appTauY = V[2];
}

// what a motor really does with command c: clipped to 0..1, off below the deadzone
static float motorApplied(float c) { return (c < DEADZONE) ? 0.0f : fminf(c, 1.0f); }

tableApplied_t tableMix(control_t *control, float u, float d, float v, float s) {
  if (steerFirst) {
    // Top end, steering first: keep d (up to what can ever fit between the deadzone and mMax) and lower u
    // so the motor going up stays at or under mMax. The caller's cap on |d| (adrc.dMax) therefore also caps
    // how far pitch can be pushed down: u >= mMax - dMax.
    const float dFit = 0.5f * (mMax - DZ_ROOM);
    d = fminf(fmaxf(d, -dFit), dFit);
    if (u + fabsf(d) > mMax) { u = mMax - fabsf(d); }
    // Bottom end, pitch first (as below): shrink d so the motor going down stays above the deadzone.
    const float roomLow = fmaxf(u - DZ_ROOM, 0.0f);
    d = fminf(fmaxf(d, -roomLow), roomLow);
  } else {
    // Pitch first: limit |d| so both rear motors stay inside [DEADZONE, mMax]. Their mean stays u
    // (pitch untouched) and neither motor drops out. If u is below the deadzone or at mMax, d = 0.
    const float room = fmaxf(fminf(mMax - u, u - DZ_ROOM), 0.0f);
    d = fminf(fmaxf(d, -room), room);
  }

  float m[4];
  m[0] = front     + v - s;   // m1 front-right
  m[1] = u     + d - v - s;   // m2 back-right  (+d: more right-rear push -> turns LEFT)
  m[2] = u     - d + v + s;   // m3 back-left
  m[3] = front     - v + s;   // m4 front-left
  m[1] = fminf(m[1], mMax);   // rear-pair cap (pitch + steering)
  m[2] = fminf(m[2], mMax);
  for (int i = 0; i < 4; i++) {
    control->normalizedForces[i] = fminf(fmaxf(m[i], 0.0f), 1.0f);  // saturation
  }
  const float a2 = motorApplied(m[1]), a3 = motorApplied(m[2]);      // what m2, m3 really do
  return (tableApplied_t){ .u = 0.5f * (a2 + a3), .d = 0.5f * (a2 - a3) };
}

float headingRateDps(const sensorData_t *sensors, float thetaRad) {
  return sensors->gyro.z * cosf(thetaRad) - sensors->gyro.x * sinf(thetaRad);
}

float sysidSteerPulse(void) { return pulseTick() ? dD : 0.0f; }

void sysidTable(control_t *control, const setpoint_t *setpoint, const sensorData_t *sensors,
                const state_t *state, const stabilizerStep_t step) {
  control->controlMode = controlModeForce;
  if (RATE_DO_EXECUTE(ATTITUDE_RATE, step)) {
    thetaC = -contPitchDeg(state, &pitchPrev, !tableWasOn);
    tableWasOn = true;
    headingRateC = headingRateDps(sensors, radians(thetaC));
    const bool on = pulseTick();
    cmdD = on ? dD : 0.0f;
    const tableApplied_t a = tableMix(control, thrust + (on ? dY : 0.0f), cmdD, 0.0f, 0.0f);
    appU = a.u;
    appD = a.d;
  }
  if (setpoint->thrust == 0) {                             // stop / kill switch
    for (int i = 0; i < 4; i++) { control->normalizedForces[i] = 0.0f; }
  }
}

PARAM_GROUP_START(sysid)
PARAM_ADD(PARAM_UINT8,  mode,    &mode)
PARAM_ADD(PARAM_FLOAT,  thrust,  &thrust)
PARAM_ADD(PARAM_FLOAT,  dY,      &dY)
PARAM_ADD(PARAM_FLOAT,  dD,      &dD)
PARAM_ADD(PARAM_FLOAT,  tauX,    &tauX)
PARAM_ADD(PARAM_FLOAT,  tauY,    &tauY)
PARAM_ADD(PARAM_UINT16, pulseMs, &pulseMs)
PARAM_ADD(PARAM_UINT8,  go,      &go)
PARAM_GROUP_STOP(sysid)

PARAM_GROUP_START(tableMix)
PARAM_ADD(PARAM_FLOAT,  front,   &front)
PARAM_ADD(PARAM_FLOAT,  mMax,    &mMax)
PARAM_ADD(PARAM_UINT8,  steerFirst, &steerFirst)
PARAM_GROUP_STOP(tableMix)

LOG_GROUP_START(sysid)
LOG_ADD(LOG_FLOAT, u,    &appU)
LOG_ADD(LOG_FLOAT, d,    &cmdD)      // steering delta commanded
LOG_ADD(LOG_FLOAT, dSat, &appD)      // steering delta actually applied: (m2 - m3) / 2 after limits + deadzone
LOG_ADD(LOG_FLOAT, headingRate, &headingRateC) // heading rate, deg/s
LOG_ADD(LOG_FLOAT, theta, &thetaC)
LOG_ADD(LOG_FLOAT, tauX, &appTauX)
LOG_ADD(LOG_FLOAT, tauY, &appTauY)
LOG_GROUP_STOP(sysid)

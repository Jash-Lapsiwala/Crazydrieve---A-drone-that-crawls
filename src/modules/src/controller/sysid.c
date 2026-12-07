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

static float    front = 0.0f; // tableMix.front: base f on m1,m4, 0..1. Keep 0 or > DEADZONE (+ room for |v|,|s| later)

static uint8_t  mode = 0; // 0: sysid off, 1: table open-loop, 2: pulse on top of LQR (MODE 2 NOT READY YET)
static float    thrust = 0.3f; // mode 1: base command on m2,m3 between pulses, 0..1: spinning, but too low to lift
static float    dY = 0.0f; // mode 1: pulse step on m2,m3: u = thrust + dY during the pulse
static float    tauX = 0, tauY = 0; // mode 2: pulse size, N*m (LQR works in N*m)
static uint16_t pulseMs = 300; // pulse length (ms)
static uint8_t  go = 0; // host (computer) sets 1 -> one pulse; firmware clears it

static uint32_t ticksLeft = 0;
static float appU; // logged, mode 1: u actually applied on m2,m3 (after clip + deadzone)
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

float tableMix(control_t *control, float u, float v, float s) {
  float m[4];
  m[0] = front + v - s;   // m1 front-right
  m[1] = u     - v - s;   // m2 back-right
  m[2] = u     + v + s;   // m3 back-left
  m[3] = front - v + s;   // m4 front-left
  for (int i = 0; i < 4; i++) {
    control->normalizedForces[i] = fminf(fmaxf(m[i], 0.0f), 1.0f);  // saturation
  }
  return 0.5f * (motorApplied(m[1]) + motorApplied(m[2]));           // rear-pair u actually applied
}

void sysidTable(control_t *control, const setpoint_t *setpoint, const state_t *state, const stabilizerStep_t step) {
  control->controlMode = controlModeForce;
  if (RATE_DO_EXECUTE(ATTITUDE_RATE, step)) {
    thetaC = -contPitchDeg(state, &pitchPrev, !tableWasOn);
    tableWasOn = true;
    appU = tableMix(control, thrust + (pulseTick() ? dY : 0.0f), 0.0f, 0.0f);
  }
  if (setpoint->thrust == 0) {                             // stop / kill switch
    for (int i = 0; i < 4; i++) { control->normalizedForces[i] = 0.0f; }
  }
}

PARAM_GROUP_START(sysid)
PARAM_ADD(PARAM_UINT8,  mode,    &mode)
PARAM_ADD(PARAM_FLOAT,  thrust,  &thrust)
PARAM_ADD(PARAM_FLOAT,  dY,      &dY)
PARAM_ADD(PARAM_FLOAT,  tauX,    &tauX)
PARAM_ADD(PARAM_FLOAT,  tauY,    &tauY)
PARAM_ADD(PARAM_UINT16, pulseMs, &pulseMs)
PARAM_ADD(PARAM_UINT8,  go,      &go)
PARAM_GROUP_STOP(sysid)

PARAM_GROUP_START(tableMix)
PARAM_ADD(PARAM_FLOAT,  front,   &front)
PARAM_GROUP_STOP(tableMix)

LOG_GROUP_START(sysid)
LOG_ADD(LOG_FLOAT, u,    &appU)
LOG_ADD(LOG_FLOAT, theta, &thetaC)
LOG_ADD(LOG_FLOAT, tauX, &appTauX)
LOG_ADD(LOG_FLOAT, tauY, &appTauY)
LOG_GROUP_STOP(sysid)

#include <math.h>
#include "sysid.h"
#include "controller_lqr.h"
#include "attitude_controller.h"   // ATTITUDE_RATE
#include "param.h"
#include "log.h"

#define DEADZONE 7012.0f   // counts; below this the firmware turns a motor off (THRUST_MIN)

static uint8_t  mode = 0; // 0: sysid off, 1: table open-loop, 2: pulse on top of LQR (MODE 2 NOT READY YET)
static float    thrust = 0.0f; // mode 1: per-motor thrust, fraction of 65535
static float    tauX = 0, tauY = 0; // pulse size, N*m
static uint16_t pulseMs = 600; // pulse length (ms)
static uint8_t  go = 0; // host (computer) sets 1 -> one pulse; firmware clears it

static uint32_t ticksLeft = 0;
static float appTauX, appTauY; // logged: torque actually applied (mode 2 = LQR + pulse)

bool sysidTableMode(void) { return mode == 1; }

static void pulseTick(float *tx, float *ty) {
  if (go) { ticksLeft = (uint32_t)pulseMs * ATTITUDE_RATE / 1000; go = 0; }
  if (ticksLeft) { ticksLeft--; *tx = tauX; *ty = tauY; }
  else           { *tx = 0.0f;  *ty = 0.0f; }
}

void sysidAddTorque(float V[4]) { // called by controllerLqr at 500 Hz, to add pulse command on top of hover 
  if (mode == 2) { float tx, ty; pulseTick(&tx, &ty); V[1] += tx; V[2] += ty; }
  appTauX = V[1]; appTauY = V[2];
}

void sysidAddToCounts(control_t *control) {   // PID path, called at 500 Hz
  float W[4] = {0, 0, 0, 0}, u[4];
  if (mode == 2) { pulseTick(&W[1], &W[2]); }
  lqrWrenchToCounts(0.0f, W, u);              // pulse -> counts (no base thrust)
  float roll  = control->roll  + u[1];
  float pitch = control->pitch + u[2];
  control->roll  = (int16_t)fminf(fmaxf(roll,  -32767.0f), 32767.0f);
  control->pitch = (int16_t)fminf(fmaxf(pitch, -32767.0f), 32767.0f);
  lqrCountsToTorque(control->roll, control->pitch, &appTauX, &appTauY);  // log total
}

void sysidTable(control_t *control, const setpoint_t *setpoint, const stabilizerStep_t step) {
  control->controlMode = controlModeForce;                 // per-motor 0..1, no int16 cap
  if (RATE_DO_EXECUTE(ATTITUDE_RATE, step)) {
    float W[4] = {0, 0, 0, 0}, u[4];
    pulseTick(&W[1], &W[2]);
    lqrWrenchToCounts(thrust, W, u);                       // same conversion as before, unclamped
    const float T = u[0], r = u[1] / 2.0f, p = u[2] / 2.0f;
    float m[4] = { T - r + p, T - r - p, T + r - p, T + r + p };   // same mix as legacy

    for (int i = 0; i < 4; i++) {
      m[i] = fminf(fmaxf(m[i], 0.0f), 65535.0f);           // what the motor can actually do
      control->normalizedForces[i] = m[i] / 65535.0f;
      if (m[i] < DEADZONE) { m[i] = 0.0f; }                // what it really does (off below deadzone)
    }

    // log the torque actually applied, after clipping + deadzone
    const float rollAct  = (-m[0] - m[1] + m[2] + m[3]) / 2.0f;
    const float pitchAct = ( m[0] - m[1] - m[2] + m[3]) / 2.0f;
    lqrCountsToTorque(rollAct, pitchAct, &appTauX, &appTauY);
  }
  if (setpoint->thrust == 0) {                             // stop / kill switch
    for (int i = 0; i < 4; i++) { control->normalizedForces[i] = 0.0f; }
  }
}

PARAM_GROUP_START(sysid)
PARAM_ADD(PARAM_UINT8,  mode,    &mode)
PARAM_ADD(PARAM_FLOAT,  thrust,  &thrust)
PARAM_ADD(PARAM_FLOAT,  tauX,    &tauX)
PARAM_ADD(PARAM_FLOAT,  tauY,    &tauY)
PARAM_ADD(PARAM_UINT16, pulseMs, &pulseMs)
PARAM_ADD(PARAM_UINT8,  go,      &go)
PARAM_GROUP_STOP(sysid)

LOG_GROUP_START(sysid)
LOG_ADD(LOG_FLOAT, tauX, &appTauX)
LOG_ADD(LOG_FLOAT, tauY, &appTauY)
LOG_GROUP_STOP(sysid)
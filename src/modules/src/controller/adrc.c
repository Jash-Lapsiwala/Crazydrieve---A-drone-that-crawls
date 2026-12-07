/*
 * adrc.c - pitch-only ADRC to tip the drone from flat on the table up onto its edge.
 *
 * Plant (lumped):  theta_ddot = b0*u + d
 *   u  = command on the rear pair m2,m3, normalizedForces units (tableMix). The front pair m1,m4
 *        runs at the fixed base tableMix.front (0 = off); it sits on the pivot edge, ~no lever arm.
 *        One-sided: u in [0, uMax]. It can't pull back; only gravity does.
 *   b0 = rad/s^2 per unit u, from sysid (same tableMix.front!): slope of theta_ddot vs logged sysid.u.
 *   d  = everything else (gravity about the edge, ground contact, front base, b0 error): the ESO estimates it.
 *
 * ESO (rate is measured, so a 2-state observer on w):
 *   z2_dot = z3 + b0*u_sat + 2*wo*(w - z2)
 *   z3_dot =               wo^2*(w - z2)
 * Control (PD on measured theta, w; cancel z3):
 *   u = ( kp*(r - theta) - kd*w - z3 ) / b0
 *   (bandwidth tuning would be kp = wc^2, kd = 2*wc; here kp, kd are set directly)
 *
 * Runs at ATTITUDE_RATE (500 Hz), forward Euler. Output = tableMix (force mode,
 * clip + deadzone). The u that survives the clip/deadzone goes back into the ESO (u_sat).
 */
#include <math.h>
#include "adrc.h"
#include "sysid.h"                 // tableMix, contPitchDeg
#include "attitude_controller.h"   // ATTITUDE_RATE
#include "param.h"
#include "log.h"

#define DT        (1.0f / ATTITUDE_RATE)
#define DEG2RAD   0.017453293f

// ---------------- params (set from Python) ----------------
static uint8_t enable  = 0;        // adrc.enable: 1 = ADRC owns the motors (table mode)
static float   b0      = 0.0f;     // rad/s^2 per unit u, from sysid. MUST be set before enabling
static float   kp      = 36.0f;    // 1/s^2, angle gain: rad/s^2 of desired accel per rad of error (wc=6 -> 36)
static float   kd      = 12.0f;    // 1/s, rate gain: rad/s^2 of desired accel per rad/s of rate (wc=6 -> 12)
static float   wo      = 24.0f;    // rad/s, observer bandwidth (~3-5x the loop's speed, sqrt(kp))
static float   refDeg  = 75.0f;    // final pitch target, deg (near 85+ the hold force drops below the motor minimum)
static float   rampDps = 45.0f;    // reference slew, deg/s (0 = step); slow: it can't pull back from overshoot
static float   uMax    = 1.0f;     // upper clamp on u (top pair); lower clamp is 0
static float   setBand = 5.0f;     // settled if |theta - refDeg| <= setBand  [deg]
static float   setW    = 10.0f;    //        and |z2| <= setW                [deg/s]
static float   setTime = 0.2f;     //        for this long without a break   [s]
// ---------------------------------------------------------

static float z2, z3;               // ESO: rate estimate, disturbance estimate
static float r;                    // ramped reference, rad
static float theta, w, uCmd, uSat; // logged
static float settleT;              // time spent inside the settle window, s
static uint8_t settled;            // logged: 1 = held the target long enough -> Python hands off to rolling
static bool  wasOn = false;
static float pitchPrev;            // unwrap memory for contPitchDeg

bool adrcEnabled(void) {
  if (!enable) { wasOn = false; }  // so turning it back on re-inits the observer + settle timer
  return enable != 0;
}

static void adrcReset(float th, float om) {
  z2 = om; z3 = 0.0f; r = th; uSat = 0.0f;
  settleT = 0.0f; settled = 0;
}

void adrcTable(control_t *control, const setpoint_t *setpoint,
               const sensorData_t *sensors, const state_t *state,
               const stabilizerStep_t step)
{
  control->controlMode = controlModeForce;
  if (!wasOn) {                                      // first tick(s) after enable: don't apply leftover
    for (int i = 0; i < 4; i++) { control->normalizedForces[i] = 0.0f; }  // values from an old run
  }

  if (RATE_DO_EXECUTE(ATTITUDE_RATE, step)) {
    // theta = -pitch, w = gyro.y (same convention as controller_lqr.c).
    // Pitch from the quaternion (contPitchDeg), so it stays correct past 90 deg.
    // Check with a sysid log: +dY must give +gyro.y and +sysid.theta.
    theta = -contPitchDeg(state, &pitchPrev, !wasOn) * DEG2RAD;
    w     =  sensors->gyro.y * DEG2RAD;

    if (!wasOn) { adrcReset(theta, w); wasOn = true; }

    // reference ramp
    const float rFinal = refDeg * DEG2RAD;
    if (rampDps <= 0.0f) { r = rFinal; }
    else {
      const float stepR = rampDps * DEG2RAD * DT;
      r += fminf(fmaxf(rFinal - r, -stepR), stepR);
    }

    // control law
    uCmd = (kp * (r - theta) - kd * w - z3) / b0;
    uCmd = fminf(fmaxf(uCmd, 0.0f), uMax);       // one-sided: the top pair can only push
    uSat = tableMix(control, uCmd, 0.0f, 0.0f);  // rear pair = u, front = tableMix.front; returns u actually applied
    // (takes into account clipping and deadzone)

    // ESO update, using u_sat (to not throw off z3 disturbance when saturated / in deadzone)
    const float e = w - z2;
    z2 += DT * (z3 + b0 * uSat + 2.0f * wo * e);
    z3 += DT * (wo * wo * e);

    // settle check: switch to rolling once
    //             near the target angle and (filtered observed) rate near zero, continuously for setTime.
    // Uses z2, the observer's rate estimate, bc smoother than raw gyro.
    const bool inWindow = fabsf(theta / DEG2RAD - refDeg) <= setBand && fabsf(z2 / DEG2RAD) <= setW;
    settleT = inWindow ? settleT + DT : 0.0f;
    settled = settleT >= setTime;
  }

  if (setpoint->thrust == 0) {                       // stop / kill switch
    for (int i = 0; i < 4; i++) { control->normalizedForces[i] = 0.0f; }
    wasOn = false;                                   // re-init observer next time
  }
}

PARAM_GROUP_START(adrc)
PARAM_ADD(PARAM_UINT8, enable,  &enable)
PARAM_ADD(PARAM_FLOAT, b0,      &b0)
PARAM_ADD(PARAM_FLOAT, kp,      &kp)
PARAM_ADD(PARAM_FLOAT, kd,      &kd)
PARAM_ADD(PARAM_FLOAT, wo,      &wo)
PARAM_ADD(PARAM_FLOAT, refDeg,  &refDeg)
PARAM_ADD(PARAM_FLOAT, rampDps, &rampDps)
PARAM_ADD(PARAM_FLOAT, uMax,    &uMax)
PARAM_ADD(PARAM_FLOAT, setBand, &setBand)
PARAM_ADD(PARAM_FLOAT, setW,    &setW)
PARAM_ADD(PARAM_FLOAT, setTime, &setTime)
PARAM_GROUP_STOP(adrc)

LOG_GROUP_START(adrc)
LOG_ADD(LOG_FLOAT, theta, &theta)
LOG_ADD(LOG_FLOAT, w,     &w)
LOG_ADD(LOG_FLOAT, r,     &r)
LOG_ADD(LOG_FLOAT, z2,    &z2)
LOG_ADD(LOG_FLOAT, z3,    &z3)
LOG_ADD(LOG_FLOAT, uCmd,  &uCmd)
LOG_ADD(LOG_FLOAT, uSat,  &uSat)
LOG_ADD(LOG_UINT8, settled, &settled)
LOG_GROUP_STOP(adrc)

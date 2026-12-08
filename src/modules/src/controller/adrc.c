/*
 * adrc.c - pitch-only ADRC to tip the drone from flat on the table up onto its edge.
 *
 * Plant (lumped):  theta_ddot = b0*u + d
 *   u  = command on the rear pair m2,m3, normalizedForces units (tableMix). The front pair m1,m4
 *        runs at the fixed base tableMix.front (0 = off); it sits on the pivot edge, ~no lever arm.
 *        One-sided: u in [uMin, uMax]. It can't pull back; only gravity does.
 *        uMin (floor) just above the deadzone keeps the rear pair spinning, so the observer works from the
 *        first tick and the start no longer depends on kp*refDeg/b0 > deadzone.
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
 * Heading (a copy of the above, on the rear-pair difference; psi = heading, + = left):
 *   psi_ddot = b0Psi*delta + f        f = steady pull + spin runaway (~lambda*psi_dot) + b0Psi error
 *   ESO on the measured heading rate (headingRate = wz*cos(theta) - wx*sin(theta)):
 *     zp2_dot = zp3 + b0Psi*delta_sat + 2*woPsi*(psi_dot - zp2)
 *     zp3_dot =                   woPsi^2*(psi_dot - zp2)
 *   delta = ( kpPsi*(psiRef - psi) - kdPsi*psi_dot - zp3 ) / b0Psi,  clamped to +-dMax, + sysid steering pulse
 *   psiRef = heading when ADRC turns on. b0Psi = 0 turns the heading loop off (delta = pulse only).
 *   Mixer: m2 = u + delta, m3 = u - delta. tableMix limits delta so pitch (the mean) is untouched.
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
static float   b0      = 200.0f;     // rad/s^2 per unit u, from sysid. MUST be set before enabling
static float   kp      = 32.0f;    // 1/s^2, angle gain: rad/s^2 of desired accel per rad of error (wc=6 -> 36)
static float   kd      = 15.0f;    // 1/s, rate gain: rad/s^2 of desired accel per rad/s of rate (wc=6 -> 12)
static float   wo      = 24.0f;    // rad/s, observer bandwidth (~3-5x the loop's speed, sqrt(kp))
static float   refDeg  = 25.0f;    // final pitch target, deg (near 85+ the hold force drops below the motor minimum)
static float   rampDps = 20.0f;    // reference slew, deg/s (0 = step); slow: it can't pull back from overshoot
static float   uMax    = 0.85f;     // pitch-only cap on u (top pair). Motors with steering: tableMix.mMax
static float   uMin    = 0.12f;     // floor on u: 0 = off (old behaviour), else just above the deadzone (~0.12).
                                   // Keep it small: near the self-balance angle (~50 deg) it can push the drone over
// heading loop (rear-pair steering delta: m2 = u + delta, m3 = u - delta, + = turn left)
static float   b0Psi   = 200.0f;     // rad/s^2 of heading accel per unit delta (pulse test: ~125-220). 0 = heading loop OFF
static float   kpPsi   = 0.0f;     // 1/s^2, heading gain (0 = rate damping only). wc^2
static float   kdPsi   = 20.0f;    // 1/s, heading-rate gain. 2*wc; must beat the spin runaway (~8-12 /s)
static float   woPsi   = 40.0f;    // rad/s, heading observer bandwidth: well above the runaway and wc
static float   dMax    = 0.25f;    // cap on |delta| from the loop (= room above the pitch cap; tableMix also limits it)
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
static float delta, dSat;          // logged: steering commanded (loop + sysid pulse) / actually applied, (m2 - m3) / 2
static float zp2, zp3;             // heading ESO: heading-rate estimate [rad/s], disturbance estimate [rad/s^2] (logged: z3Psi)
static float psiRef;               // heading to hold, rad = heading when ADRC turned on
static float headingRate;          // logged: heading rate (turn rate seen from above), rad/s
static float phi, psi, wx, wz;     // logged only (not used by the control law): roll, yaw [rad], gyro.x, gyro.z [rad/s]
static float psiDeg;               // unwrapped yaw, deg (keeps counting through a spin instead of jumping at +-180)

bool adrcEnabled(void) {
  if (!enable) { wasOn = false; }  // so turning it back on re-inits the observer + settle timer
  return enable != 0;
}

static void adrcReset(float th, float om) {
  z2 = om; z3 = 0.0f; r = th; uSat = 0.0f; dSat = 0.0f;
  settleT = 0.0f; settled = 0;
  zp2 = headingRate; zp3 = 0.0f; psiRef = psi;     // heading: hold the heading we start with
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

    // Roll/yaw, logged to study the steering. Signs as the estimator gives them:
    // phi = attitude.roll, psi = attitude.yaw (unwrapped), wx = +gyro.x, wz = +gyro.z.
    if (!wasOn) { psiDeg = state->attitude.yaw; }
    else {
      float dPsi = state->attitude.yaw - psiDeg;
      dPsi -= 360.0f * roundf(dPsi / 360.0f);
      psiDeg += dPsi;
    }
    phi = state->attitude.roll * DEG2RAD;
    psi = psiDeg * DEG2RAD;
    wx  = sensors->gyro.x * DEG2RAD;
    wz  = sensors->gyro.z * DEG2RAD;
    headingRate = headingRateDps(sensors, theta) * DEG2RAD;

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
    uCmd = fminf(fmaxf(uCmd, uMin), uMax);       // one-sided: the top pair can only push; floor keeps it spinning
    // heading loop (off while b0Psi = 0) + optional sysid pulse (sysid.dD, fired by sysid.go).
    float dLoop = 0.0f;
    if (b0Psi > 0.0f) {
      dLoop = (kpPsi * (psiRef - psi) - kdPsi * headingRate - zp3) / b0Psi;
      dLoop = fminf(fmaxf(dLoop, -dMax), dMax);
    }
    delta = dLoop + sysidSteerPulse();               // tableMix limits it further so pitch wins
    const tableApplied_t a = tableMix(control, uCmd, delta, 0.0f, 0.0f);  // front = tableMix.front
    uSat = a.u;   // u and delta actually applied (after limits, clipping and deadzone)
    dSat = a.d;

    // ESO update, using u_sat (to not throw off z3 disturbance when saturated / in deadzone)
    const float e = w - z2;
    z2 += DT * (z3 + b0 * uSat + 2.0f * wo * e);
    z3 += DT * (wo * wo * e);

    // heading ESO update, using delta_sat (what m2, m3 really did)
    if (b0Psi > 0.0f) {
      const float ep = headingRate - zp2;
      zp2 += DT * (zp3 + b0Psi * dSat + 2.0f * woPsi * ep);
      zp3 += DT * (woPsi * woPsi * ep);
    }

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
PARAM_ADD(PARAM_FLOAT, uMin,    &uMin)
PARAM_ADD(PARAM_FLOAT, b0Psi,   &b0Psi)
PARAM_ADD(PARAM_FLOAT, kpPsi,   &kpPsi)
PARAM_ADD(PARAM_FLOAT, kdPsi,   &kdPsi)
PARAM_ADD(PARAM_FLOAT, woPsi,   &woPsi)
PARAM_ADD(PARAM_FLOAT, dMax,    &dMax)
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
LOG_ADD(LOG_FLOAT, delta, &delta)
LOG_ADD(LOG_FLOAT, dSat,  &dSat)
LOG_ADD(LOG_FLOAT, headingRate, &headingRate)
LOG_ADD(LOG_UINT8, settled, &settled)
LOG_ADD(LOG_FLOAT, phi,   &phi)
LOG_ADD(LOG_FLOAT, psi,   &psi)
LOG_ADD(LOG_FLOAT, wx,    &wx)
LOG_ADD(LOG_FLOAT, wz,    &wz)
LOG_ADD(LOG_FLOAT, z3Psi, &zp3)
LOG_GROUP_STOP(adrc)

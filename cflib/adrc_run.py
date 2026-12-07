import math
import time
import cflib.crtp as crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
import cflib_control as cc

# Table test: ADRC tips the drone from flat up onto its edge on the top pair (m2 = m3 = u, m1 = m4 = 0).
# Space / Esc / Ctrl+C = kill.

B0       = 200    # rad/s^2 per unit u, from sysid: slope of theta_ddot [rad/s^2] vs sysid.u over the pulse sizes
# Control law: u = (KP*(r - theta) - KD*w - z3) / B0   (theta in rad, w in rad/s)
# Well-damped starting point from a bandwidth wc: KP = wc^2, KD = 2*wc  (wc=6 -> 36, 12)
KP       = 32.0  # 36  # 1/s^2: higher = pushes harder per rad of error. With U_MIN = 0: must give KP*REF_rad/B0 > 0.107 or it never starts
KD       = 15.0  # 12  # 1/s:   higher = more braking on rate (less overshoot, more sensitive to gyro noise)
WO       = 24.0    # rad/s  observer bandwidth: ~3-5x sqrt(KP)
REF_DEG  = 25.0    # near 85+ the hold force drops below the motor minimum -> chatter; hand off to rolling instead
RAMP_DPS = 20.0    # reference slew; slow, since it can't pull back from overshoot (only gravity can)
U_MAX    = 0.85     # pitch-only cap on u (0..1)
U_MIN    = 0.12     # floor on u: just above the 0.107 deadzone, so the motors spin from the start for any REF_DEG.
                    # 0 = off. Keep small: near the ~50 deg self-balance angle it can push the drone over
M_MAX    = 1.0      # cap on each rear motor with pitch + steering together; > U_MAX leaves steering room at the pitch cap
FRONT    = 0.0     # fixed base on front pair m1,m4: 0 = off, else > 0.107. Must match sysid_run.py FRONT (B0 was measured with it)
RUN_S    = 10

# Steering, rear pair only: m2 = u + delta, m3 = u - delta (front stays off). + = turn LEFT (same sign as heading
# psi; pulse test 20261207_150831 agreed). Firmware limits delta so pitch is untouched (logged: adrc.dSat).
# Heading ADRC (same form as pitch):  delta = (KP_PSI*(psiRef - psi) - KD_PSI*headingRate - z3Psi) / B0_PSI
#   psiRef = heading when ADRC turns on. Step 1: KP_PSI = 0 (rate damping only), then add KP_PSI (wc^2).
B0_PSI     = 200.0  # rad/s^2 per unit delta (pulse test: ~125-220; high end = gentler). 0 = heading loop OFF
KP_PSI     = 0.0    # 1/s^2: heading hold (wc^2, e.g. 100 for wc = 10). 0 = rate damping only
KD_PSI     = 20.0   # 1/s:   turn-rate damping (2*wc). Must beat the spin runaway (~8-12 /s)
WO_PSI     = 40.0   # rad/s: heading observer bandwidth, well above the runaway and wc
D_MAX      = 0.25   # cap on |delta| from the heading loop. Lifting a wheel needs ~1.7.
                    # With STEER_FIRST = 1 it also caps how far pitch can be pushed down: u >= M_MAX - D_MAX (0.75)
STEER_FIRST = 1     # 1 = steering first at the top end: if u + |delta| > M_MAX, pitch u is lowered to fit
                    #     (less thrust -> slower, only while steering needs it). 0 = pitch first (old behaviour)

D_PULSE    = 0.0    # steering pulse on top of the loop, for tests only. 0 = no pulse
D_PULSE_AT = 1.5    # s after ADRC turns on (pick a time when pitch is steady)
D_PULSE_MS = 300    # pulse length

cc.LOG_GROUPS = [
    ("ADRC", 10, [("adrc.theta", "float"), ("adrc.w", "float"), ("adrc.r", "float"),
                  ("adrc.z2", "float"), ("adrc.z3", "float")]),
    ("U",    10, [("adrc.uCmd", "float"), ("adrc.uSat", "float"),       # pitch command / applied
                  ("adrc.delta", "float"), ("adrc.dSat", "float"),      # steering command / applied
                  ("stateEstimate.pitch", "float"), ("adrc.settled", "uint8_t")]),
    ("RollYaw", 10, [("adrc.phi", "float"), ("adrc.psi", "float"),   # roll, yaw (unwrapped), rad
                     ("adrc.wx", "float"), ("adrc.wz", "float"),     # gyro.x, gyro.z, rad/s
                     ("adrc.headingRate", "float"),                  # heading rate (turn rate seen from above), rad/s
                     ("adrc.z3Psi", "float")]),                      # heading observer's disturbance estimate, rad/s^2
    ("Motors", 10, [("motor.m1", "uint32_t"), ("motor.m2", "uint32_t"),
                    ("motor.m3", "uint32_t"), ("motor.m4", "uint32_t"),
                    ("pm.vbat", "float")]),   # battery voltage, V (what battery compensation uses)
]
cc.CLOCK_GROUP = "ADRC"

def hold(cf, kill, rec, seconds):
    start = time.time()
    pulse_due = D_PULSE != 0
    while time.time() < start + seconds:   # keep sending setpoints, or the commander times out
        kill.check()
        if pulse_due and time.time() - start >= D_PULSE_AT:
            cf.param.set_value("sysid.go", 1)  # firmware runs one D_PULSE_MS pulse, then clears go
            rec.mark(f"steer pulse dD={D_PULSE} for {D_PULSE_MS} ms")
            pulse_due = False
        cf.commander.send_setpoint(0, 0, 0, 10000)   # any non-zero thrust; ignored
        kill.sleep(0.02)

def run(kill):
    assert B0, "set B0 from the sysid fit first"
    rec = cc.FlightRecorder()
    fname = f"adrc_{time.strftime('%Y%m%d_%H%M%S')}.xlsx"
    try:
        with SyncCrazyflie(cc.URI, cf=Crazyflie(rw_cache="./cache")) as scf:
            cf, p = scf.cf, scf.cf.param.set_value
            p("stabilizer.estimator", 1)   # complementary: no flow/range assumptions, fine on the table edge
            time.sleep(3.0)                # complementary filter converges in ~3 s (Mahony 2Kp=0.8 -> tau~1.25 s); drone flat and still
            rec.start(scf)
            p("supervisor.tmblChckEn", 0)     # we WANT to tumble
            for k, v in [("b0", B0), ("kp", KP), ("kd", KD), ("wo", WO),
                         ("refDeg", REF_DEG), ("rampDps", RAMP_DPS), ("uMax", U_MAX), ("uMin", U_MIN),
                         ("b0Psi", B0_PSI), ("kpPsi", KP_PSI), ("kdPsi", KD_PSI), ("woPsi", WO_PSI), ("dMax", D_MAX)]:
                p(f"adrc.{k}", v)
            p("tableMix.front", FRONT)
            p("tableMix.mMax", M_MAX)
            p("tableMix.steerFirst", STEER_FIRST)
            p("sysid.dD", D_PULSE)            # set every run: params stay on the drone until reboot
            p("sysid.pulseMs", D_PULSE_MS)
            try:
                kill.arm(cf, None, rec)
                # Enable ADRC BEFORE any non-zero thrust setpoint: params travel separately from
                # setpoints, so otherwise the first setpoints reach the default PID controller and
                # spin all four motors for a moment. With thrust = 0, ADRC holds every motor at 0.
                p("adrc.enable", 1)
                kill.sleep(0.3)                          # let the enable land
                cf.commander.send_setpoint(0, 0, 0, 0)   # unlock
                rec.mark(f"adrc on kp={KP} kd={KD} wo={WO} b0={B0} ref={REF_DEG} ramp={RAMP_DPS} umax={U_MAX} umin={U_MIN} front={FRONT} "
                         f"mmax={M_MAX} b0psi={B0_PSI} kppsi={KP_PSI} kdpsi={KD_PSI} wopsi={WO_PSI} dmax={D_MAX} steerfirst={STEER_FIRST} dpulse={D_PULSE}@{D_PULSE_AT}s/{D_PULSE_MS}ms")
                hold(cf, kill, rec, RUN_S)
                cf.commander.send_stop_setpoint()
            finally:
                p("adrc.enable", 0)
                p("sysid.dD", 0.0)
                p("supervisor.tmblChckEn", 1)
                kill.disarm()
                rec.stop()
    finally:
        add_deg_columns(rec)
        rec.save(fname)

# firmware logs angles in rad and rates in rad/s; these get a degree copy next to them in the sheet
DEG_COLUMNS = {
    "ADRC":    [("adrc.theta", "theta_deg"), ("adrc.r", "r_deg")],
    "RollYaw": [("adrc.phi", "phi_deg"), ("adrc.psi", "psi_deg"),
                ("adrc.wx", "wx_dps"), ("adrc.wz", "wz_dps"), ("adrc.headingRate", "headingRate_dps")],
}

def add_deg_columns(rec):
    """Append degree versions of the rad logs (see DEG_COLUMNS) to their group's columns."""
    for group, pairs in DEG_COLUMNS.items():
        cols = rec.columns[group]
        if pairs[0][1] in cols:
            continue                       # already added
        idx = [2 + cols.index(src) for src, _ in pairs]   # each row = [timestamp, host_time, *values]
        for row in rec.rows[group]:
            row += [math.degrees(row[i]) for i in idx]
        cols += [name for _, name in pairs]

if __name__ == "__main__":
    crtp.init_drivers()
    kill = cc.KillSwitch(); kill.install()
    input("Enter to start (Space/Esc = kill)... ")
    kill.busy.set()
    try:
        run(kill)
    finally:
        kill.busy.clear()

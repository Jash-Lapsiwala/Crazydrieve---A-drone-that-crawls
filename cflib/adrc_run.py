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
KP       = 32.0  # 36  # 1/s^2: higher = pushes harder per rad of error. Must give KP*REF_rad/B0 > 0.107 or it never starts
KD       = 15.0  # 12  # 1/s:   higher = more braking on rate (less overshoot, more sensitive to gyro noise)
WO       = 24.0    # rad/s  observer bandwidth: ~3-5x sqrt(KP)
REF_DEG  = 45.0    # near 85+ the hold force drops below the motor minimum -> chatter; hand off to rolling instead
RAMP_DPS = 20.0    # reference slew; slow, since it can't pull back from overshoot (only gravity can)
U_MAX    = 0.85     # upper clamp on u (0..1); lower clamp is 0
FRONT    = 0.0     # fixed base on front pair m1,m4: 0 = off, else > 0.107. Must match sysid_run.py FRONT (B0 was measured with it)
RUN_S    = 10

cc.LOG_GROUPS = [
    ("ADRC", 10, [("adrc.theta", "float"), ("adrc.w", "float"), ("adrc.r", "float"),
                  ("adrc.z2", "float"), ("adrc.z3", "float")]),
    ("U",    10, [("adrc.uCmd", "float"), ("adrc.uSat", "float"),
                  ("stateEstimate.pitch", "float"), ("adrc.settled", "uint8_t")]),
    ("Motors", 10, [("motor.m1", "uint32_t"), ("motor.m2", "uint32_t"),
                    ("motor.m3", "uint32_t"), ("motor.m4", "uint32_t"),
                    ("pm.vbat", "float")]),   # battery voltage, V (what battery compensation uses)
]
cc.CLOCK_GROUP = "ADRC"

def hold(cf, kill, seconds):
    end = time.time() + seconds
    while time.time() < end:          # keep sending setpoints, or the commander times out
        kill.check()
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
                         ("refDeg", REF_DEG), ("rampDps", RAMP_DPS), ("uMax", U_MAX)]:
                p(f"adrc.{k}", v)
            p("tableMix.front", FRONT)
            try:
                kill.arm(cf, None, rec)
                # Enable ADRC BEFORE any non-zero thrust setpoint: params travel separately from
                # setpoints, so otherwise the first setpoints reach the default PID controller and
                # spin all four motors for a moment. With thrust = 0, ADRC holds every motor at 0.
                p("adrc.enable", 1)
                kill.sleep(0.3)                          # let the enable land
                cf.commander.send_setpoint(0, 0, 0, 0)   # unlock
                rec.mark(f"adrc on kp={KP} kd={KD} wo={WO} b0={B0} ref={REF_DEG} ramp={RAMP_DPS} umax={U_MAX} front={FRONT}")
                hold(cf, kill, RUN_S)
                cf.commander.send_stop_setpoint()
            finally:
                p("adrc.enable", 0)
                p("supervisor.tmblChckEn", 1)
                kill.disarm()
                rec.stop()
    finally:
        add_deg_columns(rec)
        rec.save(fname)

def add_deg_columns(rec):
    """Append theta_deg and r_deg to the ADRC sheet (firmware logs them in rad)."""
    cols = rec.columns["ADRC"]
    if "theta_deg" in cols:
        return
    i_th = 2 + cols.index("adrc.theta")   # each row = [timestamp, host_time, *values]
    i_r  = 2 + cols.index("adrc.r")
    for row in rec.rows["ADRC"]:
        row += [math.degrees(row[i_th]), math.degrees(row[i_r])]
    cols += ["theta_deg", "r_deg"]

if __name__ == "__main__":
    crtp.init_drivers()
    kill = cc.KillSwitch(); kill.install()
    input("Enter to start (Space/Esc = kill)... ")
    kill.busy.set()
    try:
        run(kill)
    finally:
        kill.busy.clear()

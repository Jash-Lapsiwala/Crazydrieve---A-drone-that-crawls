import time
import cflib.crtp as crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.positioning.motion_commander import MotionCommander
import cflib_control as cc

# sysid is by default off unless you run this script 
# press space, esc or ctrl+C to kill 

EXPERIMENT = 1 # 1 = table, 2 = hover (2 IS NOT READY YET)
# exp 1 table mixer: rear pair m2 = m3 = u, front pair m1 = m4 = FRONT (drone pivots on the m1/m4 edge)
FRONT   = 0.0   # exp 1: fixed base on m1,m4: 0 = off, else > 0.107. Use the SAME value as adrc_run.py, so b0 matches
THRUSTS = [0.2] # exp 1: base u on m2,m3 between pulses: spinning (above deadzone 0.107) but too low to lift
DS      = [0.55] # exp 1: pulse step; u = base + d during the pulse. Several sizes -> fit b0 as slope of theta_ddot vs u
DD      = 0.0   # exp 1: steering pulse at the same time: m2 = u + DD, m3 = u - DD (rear only, + = left). 0 = off
M_MAX   = 1.0   # exp 1: cap on each rear motor (pitch + steering). Same as adrc_run.py M_MAX
TAUS    = [8.2e-3] # exp 2 only: torque N*m on top of LQR; start small
PULSE_MS = 700 # Length of pulse; short, so it lifts a bit and falls back instead of flipping
SETTLE_S = 2.0 # wait after each pulse so the drone is flat and still before the next

# Log at 100 Hz; one Excel row per SysID sample
cc.LOG_GROUPS = [
    ("SysID", 10, [("gyro.x", "float"), ("gyro.y", "float"),   # gyro.y = theta rate, deg/s
                   ("sysid.u", "float"),  # u applied on m2,m3 (after clipping + deadzone)
                   ("stateEstimate.roll", "float"),
                   ("stateEstimate.pitch", "float"),  # normal pitch (asin): folds back past 90 deg; theta = -pitch
                   ("sysid.theta", "float")]),        # full-range theta from the quaternion, deg (= ADRC theta)
    ("Steer", 10, [("sysid.d", "float"),      # steering delta commanded
                   ("sysid.dSat", "float"),   # steering delta actually applied (after limits + deadzone)
                   ("sysid.headingRate", "float"), # heading rate (turn rate seen from above), deg/s
                   ("gyro.z", "float")]),     # deg/s
    ("Motors", 10, [("motor.m1", "uint32_t"), ("motor.m2", "uint32_t"),
                    ("motor.m3", "uint32_t"), ("motor.m4", "uint32_t"),
                    ("pm.vbat", "float")]),   # battery voltage, V (what battery compensation uses)
]
cc.CLOCK_GROUP = "SysID"

def pulse(cf, rec, kill, params, keepalive=False, wait=None):
    if wait is None:
        wait = PULSE_MS / 1000 + SETTLE_S
    p = cf.param.set_value
    p("sysid.pulseMs", PULSE_MS)
    for name, val in params.items():
        p(f"sysid.{name}", val)
    rec.mark(" ".join(f"{k}={v}" for k, v in params.items() if v))
    p("sysid.go", 1)
    end = time.time() + wait
    while time.time() < end:        # exp 1 must keep sending setpoints, or the motors stop
        if keepalive:
            kill.check()
            cf.commander.send_setpoint(0, 0, 0, 10000)   # any non-zero thrust; ignored
        kill.sleep(0.02)

def hold(cf, kill, seconds):
    end = time.time() + seconds
    while time.time() < end:
        kill.check()
        cf.commander.send_setpoint(0, 0, 0, 10000)
        kill.sleep(0.02)

def run(kill):
    rec = cc.FlightRecorder()
    fname = f"sysid{EXPERIMENT}_{time.strftime('%Y%m%d_%H%M%S')}.xlsx"
    try:
        with SyncCrazyflie(cc.URI, cf=Crazyflie(rw_cache="./cache")) as scf:
            cf, p = scf.cf, scf.cf.param.set_value
            p("stabilizer.estimator", 1)   # complementary: no flow/range assumptions, fine on the table edge
            time.sleep(3.0)                # complementary filter converges in ~3 s (Mahony 2Kp=0.8 -> tau~1.25 s); drone flat and still
            rec.start(scf)
            p("supervisor.tmblChckEn", 0)
            p("sysid.pulseMs", PULSE_MS)
            try:
                if EXPERIMENT == 1:                         # ---- table ----
                    kill.arm(cf, None, rec)
                    p("tableMix.front", FRONT)
                    p("tableMix.mMax", M_MAX)
                    p("tableMix.steerFirst", 0)   # pitch first, so dY pulses are exactly what is applied
                    p("sysid.mode", 1)
                    cf.commander.send_setpoint(0, 0, 0, 0)  # unlock
                    for T in THRUSTS:
                        p("sysid.thrust", T)
                        rec.mark(f"thrust={T} front={FRONT}")
                        hold(cf, kill, 1.0) # let motors reach steady thrust
                        for d in DS:
                            pulse(cf, rec, kill, {"dY": d, "dD": DD}, keepalive=True)
                    cf.commander.send_stop_setpoint()
                else:                                       # ---- hover ----
                    p("lqr.use", 1)
                    p("sysid.mode", 2)
                    mc = MotionCommander(scf, default_height=0.5)
                    kill.arm(cf, mc, rec)
                    with mc:
                        kill.sleep(3)
                        for axis in ("y", "x"):
                            for tau in TAUS:
                                pulse(cf, rec, kill, {"tauX": tau if axis == "x" else 0,
                                                      "tauY": tau if axis == "y" else 0})
            finally:
                p("sysid.mode", 0)
                p("sysid.dD", 0.0)   # leave no steering pulse armed for the next script
                p("supervisor.tmblChckEn", 1)
                kill.disarm()
                rec.stop()
    finally:
        rec.save(fname)

if __name__ == "__main__":
    crtp.init_drivers()
    kill = cc.KillSwitch(); kill.install()
    input("Enter to start (Space/Esc = kill)... ")
    kill.busy.set()
    try:
        run(kill)
    finally:
        kill.busy.clear()
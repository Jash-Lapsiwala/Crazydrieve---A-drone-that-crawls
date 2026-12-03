import time
import cflib.crtp as crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.positioning.motion_commander import MotionCommander
import cflib_control as cc

# sysid is by default off unless you run this script 
# press space, esc or ctrl+C to kill 

EXPERIMENT = 1 # 1 = table, 2 = hover (2 IS NOT READY YET)
THRUSTS = [0.10] # exp 1 only, per-motor fraction; stay below lift-off
TAUS    = [8.2e-3] # Torque N*m; start small
PULSE_MS = 800 # Length of pulse 

# Log at 100 Hz; one Excel row per SysID sample
cc.LOG_GROUPS = [
    ("SysID", 10, [("gyro.x", "float"), ("gyro.y", "float"),
                   ("sysid.tauX", "float"), ("sysid.tauY", "float"),
                   ("stateEstimate.roll", "float"), ("stateEstimate.pitch", "float")]),
    ("Motors", 10, [("motor.m1", "uint32_t"), ("motor.m2", "uint32_t"),
                    ("motor.m3", "uint32_t"), ("motor.m4", "uint32_t")]),
]
cc.CLOCK_GROUP = "SysID"

def pulse(cf, rec, kill, axis, tau, keepalive=False, wait=1.5):
    p = cf.param.set_value
    p("sysid.pulseMs", PULSE_MS)
    p("sysid.tauX", tau if axis == "x" else 0)
    p("sysid.tauY", tau if axis == "y" else 0)
    rec.mark(f"tau{axis.upper()}={tau}")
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
            rec.start(scf)
            p("supervisor.tmblChckEn", 0)
            p("sysid.pulseMs", PULSE_MS)
            try:
                if EXPERIMENT == 1:                         # ---- table ----
                    kill.arm(cf, None, rec)
                    p("sysid.mode", 1)
                    cf.commander.send_setpoint(0, 0, 0, 0)  # unlock
                    for T in THRUSTS:
                        p("sysid.thrust", T)
                        rec.mark(f"thrust={T}")
                        hold(cf, kill, 1.0) # let motors reach steady thrust
                        for tau in TAUS:
                            pulse(cf, rec, kill, "y", tau, keepalive=True)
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
                                pulse(cf, rec, kill, axis, tau)
            finally:
                p("sysid.mode", 0)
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
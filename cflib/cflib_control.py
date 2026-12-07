import csv
import signal
import threading
import time
import traceback
from bisect import bisect_left
from bisect import bisect_right
from datetime import datetime
from statistics import median
from statistics import mean

from openpyxl import Workbook

# from getDir import getDir

import cflib.crtp as crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.positioning.motion_commander import MotionCommander 
from cflib.crazyflie.commander import Commander 

URI = "radio://0/80/2M"

MIN_PROMINENCE_M = 0.025    # a dip and the rise after it must exceed this (keep above sensor noise)
MAX_VALID_RANGE_M = 3.0     # ignore out-of-range readings from the sensor
PRINT_ZRANGE = False        # print every raw zrange reading to the terminal
FORWARD_M = 1.5             # distance of the forward leg in meters

# LQR gain matrix K #####################################################################################################
#K_FILE = getDir()

# def load_gains(path=K_FILE):
#     with open(path) as f:
#         K = [[float(v) for v in row] for row in csv.reader(f)]
#     assert len(K) == 4 and all(len(r) == 12 for r in K), "K must be 4x12"
#     return K

# def send_lqr_gains(scf, K):
#     for i in range(4):
#         for j in range(12):
#             scf.cf.param.set_value(f"lqrK.k{i}_{j}", str(K[i][j]))
#     time.sleep(1.0)   # let the writes reach the drone
#     print(f"Sent LQR gains: kZ={K[0][2]:.4g}  kPhi={K[1][5]:.4g}")
    
#########################################################################################################################

# True: the kill switch also sends the firmware's emergency stop, which locks the
# motors until the Crazyflie is power-cycled. False: it only sends a stop setpoint.
KILL_USES_EMERGENCY_STOP = True

# The Excel sheet gets one row per sample of this group; the other groups'
# latest values are carried forward onto each row.
CLOCK_GROUP = "Pose"

# Each group becomes its own log block and its own Excel sheet.
# A single log block can hold at most 26 bytes, so the variables are split up.
# (sheet name, period in ms, [(variable, type), ...])
LOG_GROUPS = [
    ("Pose", 20, [
        ("stateEstimate.x", "float"),
        ("stateEstimate.y", "float"),
        ("stateEstimate.z", "float"),
        ("stateEstimate.roll", "float"),
        ("stateEstimate.pitch", "float"),
        ("stateEstimate.yaw", "float"),
        # ("stateEstimate.vz", "float"),   
    ]),
    ("Battery", 500, [
        ("pm.vbat", "float"),
        ("pm.batteryLevel", "uint8_t"),
    ]),
    # Raw motor commands (0..65535), the final control effort sent to the motors
    ("Motors", 20, [
        ("motor.m1", "uint32_t"),
        ("motor.m2", "uint32_t"),
        ("motor.m3", "uint32_t"),
        ("motor.m4", "uint32_t")
    ]),
    # Controller outputs before mixing into motor commands
    ("Controller", 20, [
        ("controller.cmd_thrust", "float"),
        ("controller.cmd_roll", "float"),
        ("controller.cmd_pitch", "float"),
        ("controller.cmd_yaw", "float"),
        ("controller.unwrappedPitch", "float"),
    ]),
    ("Zrange", 10, [
        ("range.zrange", "uint16_t"),
    ]),
    ("MotorRequests", 20, [
        ("motor.m1req", "int32_t"),
        ("motor.m2req", "int32_t"),
        ("motor.m3req", "int32_t"),
        ("motor.m4req", "int32_t"),
    ]),
    ("Integrator", 20, [
            ("posCtl.Zi", "float"),
            ("posCtl.VZi", "float"),
            ("posCtl.targetVZ", "float"),
            ("stateEstimate.vz", "float"),
            ("ctrltarget.z", "float"),
    ]),
]


class FlightRecorder:
    """Collects log data in memory during flight and writes it to Excel afterwards."""

    def __init__(self):
        self.t0 = time.time()
        self.rows = {name: [] for name, _, _ in LOG_GROUPS}
        self.columns = {name: [v for v, _ in variables]
                        for name, _, variables in LOG_GROUPS}
        self.log_configs = {}
        self.events = []

    def _make_callback(self, name):
        columns = self.columns[name]

        def on_data(timestamp, data, logconf):
            # timestamp is the drone's clock in ms; host_time_s is this PC's clock
            # since the recorder was created. Both are saved so sheets can be aligned.
            self.rows[name].append(
                [timestamp, round(time.time() - self.t0, 4)] + [data[c] for c in columns])

        return on_data

    def start(self, scf):
        for name, period, variables in LOG_GROUPS:
            lg = LogConfig(name=name, period_in_ms=period)
            for var, vtype in variables:
                lg.add_variable(var, vtype)
            scf.cf.log.add_config(lg)

            if not lg.valid:
                print(f"WARNING: log block '{name}' is not valid "
                      f"(a variable is missing from the firmware?). Skipping it.")
                continue

            lg.data_received_cb.add_callback(self._make_callback(name))
            lg.error_cb.add_callback(
                lambda logconf, msg, n=name: print(f"Log error in '{n}': {msg}"))
            lg.start()
            self.log_configs[name] = lg

    def stop(self):
        for lg in self.log_configs.values():
            try:
                lg.stop()
                lg.delete()
            except Exception as e:
                print("Could not stop log block cleanly:", repr(e))
        self.log_configs.clear()

    def mark(self, label):
        """Record a labelled event (takeoff, landing, ...) with the host time."""
        t = round(time.time() - self.t0, 4)
        self.events.append([t, label])
        print(f"[{t:8.3f} s] {label}")

    def _merged_rows(self):
        """Build one table: one row per CLOCK_GROUP sample, with the latest known
        value of every other group carried forward onto it."""
        clock = self.rows[CLOCK_GROUP]
        others = [n for n in self.rows if n != CLOCK_GROUP]
        other_times = {n: [r[1] for r in self.rows[n]] for n in others}

        table = []
        for t_ms, t_host, *clock_vals in clock:
            row = [t_ms, t_host, ""] + clock_vals
            for n in others:
                i = bisect_right(other_times[n], t_host) - 1   # latest sample at or before t_host
                if i >= 0:
                    row += self.rows[n][i][2:]
                else:
                    row += [None] * len(self.columns[n])       # no sample received yet
            table.append(row)

        # Attach each event to the first row at or after it (or the last row)
        if table:
            row_times = [r[1] for r in table]
            for t, label in self.events:
                i = min(bisect_left(row_times, t), len(table) - 1)
                table[i][2] = f"{table[i][2]}; {label}" if table[i][2] else label
        return table

    def save(self, path):
        names = [CLOCK_GROUP] + [n for n in self.rows if n != CLOCK_GROUP]
        header = ["timestamp_ms", "host_time_s", "event"]
        for n in names:
            header += self.columns[n]

        wb = Workbook()
        ws = wb.active
        ws.title = "Flight"
        ws.append(header)
        table = self._merged_rows()
        for row in table:
            ws.append(row)
        ws.freeze_panes = "A2"

        wb.save(path)
        counts = ", ".join(f"{n}: {len(r)}" for n, r in self.rows.items())
        print(f"Saved {path}  ({len(table)} rows; raw samples {counts})")


class KillSwitchTriggered(Exception):
    """Raised inside the flight code when the kill switch has been pressed."""


class KillSwitch:
    """Emergency stop on the keyboard: Space or Esc (or Ctrl+C) while a flight is running.

    The keys are read from the terminal, so the terminal window must have focus.
    Pressing one cuts the motors immediately from the key-listener thread, without
    waiting for the flight code, which is usually blocked in a sleep.
    """

    def __init__(self):
        self.triggered = threading.Event()
        self.busy = threading.Event()       # set while a flight is running
        self._lock = threading.Lock()
        self._cf = None
        self._mc = None
        self._recorder = None

    # --- used by the flight code ---------------------------------------------------
    def check(self):
        """Raise if the kill switch has been pressed."""
        if self.triggered.is_set():
            raise KillSwitchTriggered()

    def arm(self, cf, mc, recorder):
        self.check()                        # pressed while connecting -> never take off
        self._cf, self._mc, self._recorder = cf, mc, recorder

    def disarm(self):
        # Safety net: if the button was pressed while take-off was still starting, the
        # hover thread may have been created after the first stop. Stop it again.
        if self.triggered.is_set():
            self._cut_motors()
        self._cf = self._mc = self._recorder = None

    def reset(self):
        self.triggered.clear()

    def sleep(self, seconds):
        """Like time.sleep, but wakes up at once and raises if the kill switch is pressed."""
        # Wait in short slices: on Windows a long Event.wait() blocks Ctrl+C handling.
        end = time.monotonic() + seconds
        while True:
            left = end - time.monotonic()
            if left <= 0:
                return
            if self.triggered.wait(min(left, 0.05)):
                raise KillSwitchTriggered()

    # --- the actual kill -----------------------------------------------------------
    def trigger(self, reason="kill switch"):
        with self._lock:
            first = not self.triggered.is_set()
            self.triggered.set()
        if first and self._cf is not None:
            print(f"!!! KILL SWITCH ({reason}) !!!")
            if self._recorder is not None:
                self._recorder.mark(f"KILL SWITCH ({reason})")
            self._cut_motors()

    def _cut_motors(self):
        cf, mc = self._cf, self._mc
        if cf is None:
            return

        def stop_hover_thread():
            # The thread keeps re-sending hover setpoints, which would restart the
            # motors right after a stop command, so it has to go first.
            if mc is not None:
                mc._is_flying = False       # mc.land() becomes a no-op, further commands fail fast
                th = mc._thread
                if th is not None and th.is_alive():
                    th.stop()

        def send_stops():
            for _ in range(3):
                cf.commander.send_stop_setpoint()

        def emergency_stop():
            if KILL_USES_EMERGENCY_STOP:
                cf.loc.send_emergency_stop()

        for step in (stop_hover_thread, send_stops, emergency_stop):
            try:
                step()
            except Exception as e:
                print(f"Kill switch step {step.__name__} failed:", repr(e))

    # --- the keys ------------------------------------------------------------------
    def install(self):
        """Start listening for the kill keys and take over Ctrl+C. Call from the main thread."""

        def on_sigint(signum, frame):
            if self.busy.is_set():
                self.trigger("Ctrl+C")      # during a flight: kill instead of exiting
            else:
                raise KeyboardInterrupt     # at the prompt: quit as usual

        signal.signal(signal.SIGINT, on_sigint)

        try:
            import msvcrt
        except ImportError:
            print("Note: the Space/Esc kill keys need Windows. Ctrl+C still works as a kill switch.")
            return

        def listen():
            # Only read the keyboard while a flight is running, so the
            # "Press Enter to fly" prompt keeps its own keystrokes.
            while True:
                if self.busy.is_set() and msvcrt.kbhit():
                    ch = msvcrt.getwch()
                    if ch == " ":
                        self.trigger("space bar")
                    elif ch == "\x1b":
                        self.trigger("Esc")
                else:
                    time.sleep(0.01)

        threading.Thread(target=listen, daemon=True).start()


class LocalMinDetector:
    """Finds local minima in a noisy signal.

    A minimum is confirmed only after the signal has fallen by at least
    `prominence` from the previous peak AND then risen by at least `prominence`
    from the lowest point. That way sensor noise smaller than `prominence`
    never triggers it. Confirmation therefore lags the true minimum by the
    time the signal takes to rise `prominence`.
    """

    def __init__(self, prominence):
        self.p = prominence
        self.direction = 0      # 0 = not yet known, -1 = falling, +1 = rising
        self.lo = None          # lowest value seen (used while direction == 0)
        self.hi = None          # highest value seen (used while direction == 0)
        self.ext = None         # running extreme once a direction is known

    def update(self, z):
        """Feed one sample. Returns the minimum value when one is confirmed, else None."""
        if self.direction == 0:
            self.lo = z if self.lo is None else min(self.lo, z)
            self.hi = z if self.hi is None else max(self.hi, z)
            if z > self.lo + self.p:
                self.direction, self.ext = +1, z
            elif z < self.hi - self.p:
                self.direction, self.ext = -1, z
            return None

        if self.direction == -1:                     # falling: track the lowest point
            if z < self.ext:
                self.ext = z
            elif z > self.ext + self.p:              # rose enough -> minimum confirmed
                z_min = self.ext
                self.direction, self.ext = +1, z
                return z_min
        else:                                        # rising: track the highest point
            if z > self.ext:
                self.ext = z
            elif z < self.ext - self.p:              # fell enough -> now looking for a minimum
                self.direction, self.ext = -1, z
        return None

def latest_range_m(recorder, n=3):
    vals = [r[2] for r in recorder.rows["Zrange"][-n:] if 0 < r[2] < 3000]   # raw mm
    return median(vals) / 1000.0 if vals else None

def latest_x(recorder):
    rows = recorder.rows["Pose"]
    return rows[-1][2] if rows else None

def latest_pitch(recorder):
    rows = recorder.rows["Pose"]
    return rows[-1][6] if rows else None 

def max_recent_battery_v(recorder, n=4):
    vals = [r[2] for r in recorder.rows["Battery"][-n:]]
    return mean(vals) if vals else None

def make_touchdown_check(recorder, floor_mm):
    range_rows = recorder.rows["Zrange"]
    last_sample = time.time() - recorder.t0
    stable_since = None

    def check():
        nonlocal last_sample, stable_since

        if not range_rows:
            return False

        _, sample_time, range_mm = range_rows[-1]
        age = time.time() - recorder.t0 - sample_time

        if not 0 <= age <= 0.10 or range_mm <= 0 or abs(range_mm - floor_mm) > 5:
            stable_since = None
            return False

        if sample_time <= last_sample:
            return False

        if stable_since is None or sample_time - last_sample > 0.10:
            stable_since = sample_time

        last_sample = sample_time
        return sample_time - stable_since >= 0.05

    return check

def make_step_callback(mc, recorder, kill):
    detector = LocalMinDetector(MIN_PROMINENCE_M)

    def on_data(timestamp, data, logconf):
        if kill.triggered.is_set():
            return                                   # never command anything after a kill
        raw_mm = data['range.zrange']
        z = raw_mm / 1000.0                          # mm to m
        if PRINT_ZRANGE:
            print(f"t={timestamp} ms  zrange={raw_mm} mm ({z:.3f} m)")
        if z <= 0.0 or z > MAX_VALID_RANGE_M:
            return                                   # invalid reading

        z_min = detector.update(z)
        if z_min is not None:
            print(f"Local minimum {z_min:.3f} m confirmed at t={timestamp} ms "
                  f"(current reading {z:.3f} m)")
            try:
                mc.adjust_height(z_min)
                recorder.mark(f"adjust_height({z_min:.3f}) at local minimum")
            except Exception as e:
                print("adjust_height failed:", repr(e))

    return on_data


def check_uri():
    available = crtp.scan_interfaces()
    if not available:
        print("No Crazyflies found during scan.")
        return

    for uri, name in available:
        print(f"Available URI: {uri} ({name})")


def main(kill):
    recorder = FlightRecorder()
    filename = f"flight_{datetime.now():%Y%m%d_%H%M%S}.xlsx"

    try:
        print(f"Connecting to {URI}...")
        with SyncCrazyflie(URI, cf=Crazyflie(rw_cache="./cache")) as scf:
            recorder.start(scf)

            # Sets the estimator, Auto select(0), complementary(1), extended kalman(2), **unscented kalman(3)
            estimator_val = 2
            recorder.mark(f"Estimator: {estimator_val}")
            scf.cf.param.set_value("stabilizer.estimator", estimator_val)

            # Enable flow deck with 1, disable with 0
            scf.cf.param.set_value("rangeFusion.enable", 1)

            # Enable lqr flight controller with 1, disable with 0
            # scf.cf.param.set_value("lqr.use", "1")

            # Enable angle based kill switch with 1, disable with 0
            scf.cf.param.set_value("supervisor.tmblChckEn", 1)

            # sets the limit of how far the drone is allowed to pitch
            # scf.cf.param.set_value("posCtlPid.pLimit", 15.0)

            # LQR gains and trims
            # send_lqr_gains(scf, load_gains())
            # scf.cf.param.set_value("lqr.trimRoll", "-0.5")
            # scf.cf.param.set_value("lqr.trimPitch", "-0.1")
            # scf.cf.param.set_value("lqr.fHover", "0.65")


            try:
            # #     # -------------------- Flying to table -----------------------------
                mc = MotionCommander(scf, default_height=0.5)
                kill.arm(scf.cf, mc, recorder)

                recorder.mark("takeoff")
                kill.check()
                with mc:
                    kill.sleep(2.0)
                    recorder.mark("hovering")

                    try:
                        while(max_recent_battery_v(recorder) > 3.20):
                            kill.sleep(0.01)
                        recorder.mark("Battery Too Low")   

            #             # start moving forward
            #             # recorder.mark("Moving Forward")
            #             # xref = latest_x(recorder)
            #             # mc.start_forward()

            #             # go half the distance
            #             # while((latest_x(recorder)-xref) < FORWARD_M * (0.5)):
            #             #     kill.sleep(0.01)

            #     #         # disable range fusion
            #     #         recorder.mark("Disable RangerDeck")
            #     #         scf.cf.param.set_value("rangeFusion.enable", 0)
                        
            #             # go a quarter of the distance
            #             # while((latest_x(recorder)-xref) < FORWARD_M * (0.85)):
            #             #     kill.sleep(0.01)
                        
            #     #         # enable range fusion
            #     #         z = latest_range_m(recorder)
            #     #         if z is not None:
            #     #             recorder.mark("Enable RangerDeck")
            #     #             scf.cf.param.set_value("rangeFusion.enable", 1)
            #     #             mc.adjust_height(z)
                        
            #             # go the rest of the distance
            #             # while((latest_x(recorder)-xref) < FORWARD_M):
            #             #     kill.sleep(0.01)
            #             # mc.stop()

            #             kill.sleep(5.0)

                    finally:
                        recorder.mark("aborted" if kill.triggered.is_set() else "landing")

                        confirmed = mc.land(
                            velocity=0.10,
                            touchdown=make_touchdown_check(recorder, floor_mm=18),
                            wait=kill.sleep,
                        )
        
                        recorder.mark(
                            "touchdown confirmed"
                            if confirmed
                            else "timed landing finished; touchdown unconfirmed"
                        )

            
                # -------------------- Flying to table -----------------------------

                # kill.sleep(5.0)

                # -------------------- Transition to Rolling -----------------------------

                # c = scf.cf.commander
                # c.send_setpoint(0, 0, 0, 0)
                # scf.cf.param.set_value("pdMode.rolling", 0)
                # scf.cf.param.set_value("pdMode.rolling_transition", 0)
                # kill.sleep(0.5)

                # # Transition test
                # recorder.mark("Transitioning")
                # scf.cf.param.set_value("pdMode.rolling_transition", 1)
                # while(abs(latest_pitch(recorder)) <= 50):
                #     # Sends setpoint: roll(angle), pitch(angle), yawrate(anglular velocity), thrust(10001-60000)
                #     c.send_setpoint(0, 65, 0, 60000)
                #     kill.sleep(0.01)
                # scf.cf.param.set_value("pdMode.rolling_transition", 0)

                # -------------------- Transition to Rolling -----------------------------



                # -------------------- Rolling Control -----------------------------


                # converts power distribution to rolling (Pitch and thrust only)
                # Rolling test
                # recorder.mark("Rolling")
                # scf.cf.param.set_value("pdMode.rolling", 1)
                # num = 0
                # while(num < 1000):
                #     c.send_setpoint(0, 65, 0, 40000)
                #     kill.sleep(0.01)
                #     num += 1
                # scf.cf.param.set_value("pdMode.rolling", 0)
                # recorder.mark("done rolling")

                # -------------------- Rolling Control -----------------------------

                # -------------------- Tumbling Transition -----------------------------
                
            finally:
                # re-enable angle based kill switch for future runs
                scf.cf.param.set_value("supervisor.tmblChckEn", 1)
                scf.cf.param.set_value("rangeFusion.enable", 1)
                kill.disarm()
                recorder.stop()
    finally:
        # Always write whatever was collected, even if the flight failed midway
        recorder.save(filename)


def fly_loop(kill):
    while True:
        try:
            input("Press Enter to fly (Ctrl+C to quit). During a flight, Space or Esc = KILL... ")
        except EOFError:
            return
        check_uri()
        kill.reset()
        kill.busy.set()
        try:
            main(kill)
        except Exception:
            if kill.triggered.is_set():
                print("Flight aborted by the kill switch.")
                if KILL_USES_EMERGENCY_STOP:
                    print("Power-cycle the Crazyflie before flying again.")
            else:
                print("Flight failed:")
                traceback.print_exc()
        finally:
            kill.busy.clear()


if __name__ == "__main__":
    crtp.init_drivers()

    kill = KillSwitch()
    kill.install()

    try:
        fly_loop(kill)
    except KeyboardInterrupt:
        print("Exiting")
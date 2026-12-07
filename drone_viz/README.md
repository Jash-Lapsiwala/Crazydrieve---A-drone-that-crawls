# Crazyflie flight visualization and read-only monitoring

This folder is self-contained. It never edits raw `flight_YYYYMMDD_HHMMSS.xlsx` files. Derived caches, reports, demo files, and metadata go under ignored `drone_viz/out/` and `drone_viz/metadata/` by default.

## Staged first run

1. **No drone:** follow [SETUP_WINDOWS.md](SETUP_WINDOWS.md), run `python -m drone_viz.doctor`, then `python -m drone_viz.demo`. Open `drone_viz\out\index.html`.
2. **No drone:** replay a real log: `python -m drone_viz.live_fly --replay path\flight.xlsx --speed 4`.
3. **Drone on bench, PROPELLERS REMOVED:** connect the live wrapper and confirm telemetry: `python -m drone_viz.live_fly`.
4. Real flight only after the existing safety checklist. Space, Esc, and Ctrl+C remain the original kill switch.

## Three common commands

```powershell
python -m drone_viz.tag .\logs --date 20261120 --hardware-state wheels_v2 --battery-id B1
python -m drone_viz.report .\logs --png
python -m drone_viz.live_fly
```

## Detailed flight-day instructions

Always run flight commands from the repository root. The original recorder
saves `flight_YYYYMMDD_HHMMSS.xlsx` in the current working directory, so
starting elsewhere makes the workbook harder to find.

1. Open PowerShell in the repository root and activate the toolkit environment:

   ```powershell
   .\drone_viz\.venv\Scripts\Activate.ps1
   python -m drone_viz.doctor
   ```

2. Close Bitcraze cfclient completely. Check Task Manager if necessary. cfclient
   and the scripted flight must not scan or own the Crazyradio simultaneously;
   observed contention caused `Too many packets lost` and an aborted run.

3. Connect the Crazyradio, power the Crazyflie, clear the flight area, and place
   the vehicle in the starting configuration expected by the script.

4. Choose the controller mode and launch one guarded run.

   Standard firmware PID controller (`lqr.use=0` at runtime):

   ```powershell
   python -m drone_viz.live_fly --pid --ui-kill --run-once
   ```

   Custom LQR controller (`lqr.use=1` from the original script):

   ```powershell
   python -m drone_viz.live_fly --ui-kill --run-once
   ```

   To use a different LQR gain file without changing `getDir.py`:

   ```powershell
   python -m drone_viz.live_fly --ui-kill --run-once --lqr-gains .\path\to\K.csv
   ```

5. Read the terminal confirmation. Verify that the props are clear, then press
   Enter once. `--run-once` opens the monitor and calls the existing
   `cflib_control.main(kill)` exactly once. It does not contain another flight
   implementation.

6. During flight, use the large red UI button for an emergency stop. Space,
   Esc, and Ctrl+C also use the original kill switch when the terminal has
   focus. After an emergency stop, power-cycle the Crazyflie before another
   attempt.

7. A normal terminal sequence includes `takeoff`, route events, `landing`,
   `landed`, and `Saved flight_....xlsx`. An aborted run is also saved. Do not
   edit these raw workbooks; tag and report them through the toolkit.

8. Tag and report the new file:

   ```powershell
   python -m drone_viz.tag .\flight_YYYYMMDD_HHMMSS.xlsx
   python -m drone_viz.report .\flight_YYYYMMDD_HHMMSS.xlsx
   ```

### Repeated flights

Omit `--run-once` to use the original script's repeated terminal loop:

```powershell
python -m drone_viz.live_fly --pid --ui-kill
```

The terminal asks for Enter before every run. Prefer `--run-once` for documented
experiments because it reduces accidental repeats. After the workbook is saved,
the monitor stays open so you can inspect the final traces and recorder log.
Press Ctrl+C in the terminal to close it.

## Running different scripted flight paths

The route is owned entirely by `cflib/cflib_control.py`. The visualization
wrapper never chooses waypoints, changes motion, or creates a second route. It
replaces only `FlightRecorder` with a subclass that tees samples to the UI, and
`--pid` changes only the attempted `lqr.use` write from `1` to `0`.

To run a different existing scripted route:

1. Check out the branch or revision containing that route, or have a project
   author make the intended manual route changes in `cflib_control.py`.
2. Review `main(kill)` and confirm its target height, motion commands, waits,
   deck/estimator settings, and landing path.
3. Keep `recorder.mark(...)` calls at phase boundaries. Human-readable labels
   such as `takeoff`, `hovering`, `Moving Forward`, and `landing` drive report
   segmentation and make runs auditable.
4. Keep all waits kill-aware by using the existing `kill.sleep(...)`, and keep
   the original `try/finally` landing, recorder stop, and save behavior.
5. Launch the wrapper with the same command. It imports the current
   `cflib_control.py` and therefore runs that file's current `main(kill)` route.

Examples:

- A hover-only revision of `main(kill)` produces a hover-only monitored run.
- A revision containing the project's forward leg produces takeoff, hover,
  forward, and landing segments when its event markers are present.
- A future rolling route can use additional event labels and metadata tags;
  the wrapper still remains read-only and the raw workbook stays authoritative.

Do not place flight commands in `drone_viz/live_fly.py`. Doing so would create a
second route that can diverge from the research script and its safety behavior.

### No-drone route inspection

Replay a completed workbook through the exact same live display without radio
access:

```powershell
python -m drone_viz.live_fly --replay .\flight_YYYYMMDD_HHMMSS.xlsx --speed 4
```

Use synthetic data to demonstrate warnings and plotting without hardware:

```powershell
python -m drone_viz.live_fly --simulate
```

Run all commands from the repository root with the toolkit venv active. The wrapper deliberately loads the repository's vendored `cflib`, adds `cflib/` only so the unchanged `from getDir import getDir` resolves, and verifies the package path before hardware mode. Do not launch from inside `cflib/`: there, the package itself is not importable in the normal way. Replay and simulation do not import cflib or touch the radio.

To show the last five tagged hover points for the same hardware in a read-only side panel, add `--hardware-state wheels_v2 --history-folder PATH_TO_FLIGHTS`. Metadata is read from `drone_viz/metadata/` unless `--metadata-dir` is supplied.

The optional emergency UI button is off by default. Add `--ui-kill` to show a large red button that only calls the original `KillSwitch.trigger()` path. After using it, power-cycle the Crazyflie before another flight.

For a single flight-day run, use `python -m drone_viz.live_fly --pid --ui-kill --run-once`. The terminal asks for confirmation before the UI opens, then the worker calls the existing `cflib_control.main(kill)` exactly once. It does not contain a second flight route. Without `--run-once`, the unchanged `fly_loop` terminal prompt remains available for repeated runs.

The wrapper avoids the author-specific absolute gain path without editing `getDir.py`. LQR mode defaults to `Quadcopter_Simulation_WSK\K.csv`; use `--lqr-gains PATH` to select another file. PID mode skips the unused LQR gain load entirely.

On Windows, the unchanged vendored Crazyradio driver requires Zadig's
**libusb-win32** driver for USB ID `1915:7777`; see `SETUP_WINDOWS.md`.

## Assumptions and conventions

- Hover is 1 second after the first `hovering` event until the earlier of the next event or 5 seconds after `hovering`, with mean motor duty above 1%.
- `mean motor duty × loaded pm.vbat` is a **relative energy/power proxy, not watts**. Integration is proxy×seconds, not joules.
- Battery percentage is shown but flagged unreliable under load. Voltage metrics use motor-on loaded voltage.
- A missing event/column produces unavailable metrics and warnings instead of guessing.
- Forward distance uses x displacement; path distance is also reported. Energy per metre uses forward x displacement.
- Metadata defaults to `other`; tag real runs before cross-session comparisons.

Exact hardware-state keys: `stock_pre_nov9`, `upgraded_no_wheels`, `wheels_v1`, `wheels_v2`, `other`.

## What the plots tell you

- Loaded voltage: battery sag while motors run.
- Motor duty/headroom: each `motor.m1`...`motor.m4` value is independently scaled from the firmware's 0...65535 command to 0...100% duty. This is commanded motor effort, not measured physical thrust. The mean shows compensation/headroom; the separate traces and per-motor metrics expose imbalance.
- Power proxy: whether duty rises roughly as voltage falls; it is not electrical power.
- Motor spread: persistent asymmetry can indicate wheel/frame alignment or trim issues.
- Attitude FFT: dominant hover oscillation frequencies worth inspecting in controller tuning.
- Position/z-range: drift, forward progress, and disagreement between range and state estimate.
- Rolling study: compares tagged tilt/configurations in full/mid/low loaded-voltage bins and exports the lowest-proxy configuration per bin.

## Safety and limitations

The live UI has no arm, takeoff, parameter, or motion controls. Its optional kill button is the only control and only calls the original `KillSwitch.trigger()` path. When `--ui-kill` is enabled, Space and Esc also call that same original trigger while the monitor is focused or full-screen; Ctrl+C remains the terminal kill/exit key. The read-only **Recorder states / terminal mirror** at the top shows the same timestamped states produced by `FlightRecorder.mark()` plus a few wrapper lifecycle messages (scan, controller selection, route start, completion, or failure). It deliberately does not redirect global terminal output: the original terminal remains authoritative and usable for its prompts and Ctrl+C.

Recorder callbacks perform the original append first, then a non-blocking bounded-queue offer; UI failures are logged and contained. Slow displays drop visualization frames or log lines, not flight logging samples. Crazyradio discovery, cfclient telemetry, PID runtime selection, kill handling, workbook saving, and complete scripted flights were verified on Windows hardware. Only one process can own the radio; close cfclient before the wrapper. Hardware testing observed high motor duty and individual saturation, so inspect propulsion, alignment, battery condition, and headroom before further flight work.

PNG export uses the pinned Kaleido helper and a local Chrome installation; interactive HTML is fully self-contained and does not need Chrome. Plotly and pandas are the only substantial additions beyond repository pins, chosen for readable student code and portable offline reports.

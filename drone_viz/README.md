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

The live UI is read-only: no arm, takeoff, parameter, or motion controls exist. Recorder callbacks perform the original append first, then a non-blocking bounded-queue offer; UI failures are logged and contained. Slow displays drop visualization frames, not flight logging samples. Crazyradio discovery and a read-only cfclient telemetry connection were verified, but the live wrapper, callback timing, radio-drop warnings, and thresholds still require propellers-off bench validation. No flight was performed. Only one process can own the radio.

PNG export uses the pinned Kaleido helper and a local Chrome installation; interactive HTML is fully self-contained and does not need Chrome. Plotly and pandas are the only substantial additions beyond repository pins, chosen for readable student code and portable offline reports.
